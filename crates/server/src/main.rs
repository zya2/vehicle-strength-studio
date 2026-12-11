//! vehicle-fea-server: headless HTTP job server.
//!
//! Endpoints:
//!   GET  /health             -> solver availability + version
//!   POST /jobs/loadcase      -> load-case computation (synchronous, stored as job)
//!   POST /jobs/cantilever    -> C3D20 cantilever validation via CalculiX (async job)
//!   GET  /jobs/{id}          -> job status / result
//!
//! Config via environment: PORT (default 8731), CCX_PATH, GMSH_PATH,
//! THREADS (default: min(6, cores)), DATA_DIR (default ./vehicle-fea-data).
//! Cross-platform: std::process + PathBuf only, no Unix-only APIs.

use axum::{
    extract::{Path, State},
    http::StatusCode,
    routing::{get, post},
    Json, Router,
};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use tokio::sync::Mutex;
use vehicle_fea_common::*;

#[derive(Clone)]
struct AppState {
    jobs: Arc<Mutex<HashMap<String, JobResponse>>>,
    counter: Arc<AtomicU64>,
    data_dir: PathBuf,
    threads: usize,
}

fn find_program(env_key: &str, name: &str) -> Option<PathBuf> {
    if let Ok(p) = std::env::var(env_key) {
        let pb = PathBuf::from(&p);
        if pb.exists() { return Some(pb); }
        return None;
    }
    let exe_name = if cfg!(windows) && !name.ends_with(".exe") {
        format!("{}.exe", name)
    } else {
        name.to_string()
    };
    if let Ok(path_var) = std::env::var("PATH") {
        for dir in std::env::split_paths(&path_var) {
            let cand = dir.join(&exe_name);
            if cand.exists() { return Some(cand); }
        }
    }
    None
}

fn ccx_path() -> Option<PathBuf> { find_program("CCX_PATH", "ccx") }
fn gmsh_path() -> Option<PathBuf> { find_program("GMSH_PATH", "gmsh") }

async fn health(State(st): State<AppState>) -> Json<HealthResponse> {
    let ccx = ccx_path();
    let gmsh = gmsh_path();
    Json(HealthResponse {
        status: "ok".to_string(),
        version: VERSION.to_string(),
        protocol: vehicle_fea_common::PROTOCOL_VERSION,
        ccx_available: ccx.is_some(),
        ccx_path: ccx.map(|p| p.display().to_string()),
        gmsh_available: gmsh.is_some(),
        gmsh_path: gmsh.map(|p| p.display().to_string()),
        threads: st.threads,
    })
}

async fn persist(st: &AppState, job: &JobResponse) {
    let dir = st.data_dir.join("jobs");
    let _ = tokio::fs::create_dir_all(&dir).await;
    if let Ok(text) = serde_json::to_string_pretty(job) {
        let _ = tokio::fs::write(dir.join(format!("{}.json", job.id)), text).await;
    }
}

async fn store(st: &AppState, job: JobResponse) -> JobResponse {
    persist(st, &job).await;
    st.jobs.lock().await.insert(job.id.clone(), job.clone());
    job
}

fn next_id(st: &AppState) -> String {
    let n = st.counter.fetch_add(1, Ordering::SeqCst) + 1;
    format!("job-{:06}", n)
}

async fn post_loadcase(
    State(st): State<AppState>,
    Json(req): Json<LoadCaseRequest>,
) -> (StatusCode, Json<JobResponse>) {
    let id = next_id(&st);
    match compute_load_case(&req.vehicle, &req.hardpoints, &req.case) {
        Ok(result) => {
            let job = JobResponse {
                id,
                kind: "loadcase".to_string(),
                status: "completed".to_string(),
                message: format!("{} computed", result.case_name),
                result: Some(serde_json::to_value(&result).unwrap()),
            };
            (StatusCode::OK, Json(store(&st, job).await))
        }
        Err(e) => {
            let job = JobResponse {
                id,
                kind: "loadcase".to_string(),
                status: "failed".to_string(),
                message: e,
                result: None,
            };
            (StatusCode::UNPROCESSABLE_ENTITY, Json(store(&st, job).await))
        }
    }
}

async fn post_cantilever(
    State(st): State<AppState>,
    Json(params): Json<CantileverParams>,
) -> (StatusCode, Json<JobResponse>) {
    let id = next_id(&st);
    let (inp, nn, ne) = cantilever_inp(&params);
    let theory = cantilever_theory_delta_mm();

    let Some(ccx) = ccx_path() else {
        // Honest failure: no solver -> no result. Never fabricate numbers.
        let result = CantileverResult {
            nodes: nn,
            elements: ne,
            dof_estimate: nn * 3,
            theory_delta_mm: theory,
            fem_delta_mm: None,
            error_pct: None,
            solver: "none".to_string(),
        };
        let job = JobResponse {
            id,
            kind: "cantilever".to_string(),
            status: "solver_missing".to_string(),
            message: "CalculiX (ccx) not found. Install it (see server/setup-*.sh/ps1) \
                      or set CCX_PATH. The .inp was generated but NOT solved."
                .to_string(),
            result: Some(serde_json::to_value(&result).unwrap()),
        };
        // still write the .inp for inspection
        let dir = st.data_dir.join("jobs").join(&job.id);
        let _ = tokio::fs::create_dir_all(&dir).await;
        let _ = tokio::fs::write(dir.join("cantilever.inp"), &inp).await;
        return (StatusCode::OK, Json(store(&st, job).await));
    };

    let threads = params.threads.unwrap_or(st.threads);
    let job = JobResponse {
        id: id.clone(),
        kind: "cantilever".to_string(),
        status: "running".to_string(),
        message: format!("running ccx with {} threads", threads),
        result: None,
    };
    store(&st, job.clone()).await;

    let st2 = st.clone();
    tokio::spawn(async move {
        let dir = st2.data_dir.join("jobs").join(&id);
        let _ = tokio::fs::create_dir_all(&dir).await;
        let inp_path = dir.join("cantilever.inp");
        let _ = tokio::fs::write(&inp_path, &inp).await;
        let mut cmd = tokio::process::Command::new(&ccx);
        cmd.arg("cantilever")
            .current_dir(&dir)
            .env("OMP_NUM_THREADS", threads.to_string())
            .env("CCX_NPROC_STIFFNESS", threads.to_string())
            .env("CCX_NPROC_EQUATION_SOLVER", threads.to_string());
        let run = tokio::time::timeout(std::time::Duration::from_secs(1800), cmd.output()).await;
        let finished = match run {
            Ok(Ok(out)) if out.status.success() => {
                let dat = tokio::fs::read_to_string(dir.join("cantilever.dat")).await.unwrap_or_default();
                match parse_dat_tip_delta(&dat) {
                    Some(delta) => {
                        let err = (delta - theory).abs() / theory * 100.0;
                        let result = CantileverResult {
                            nodes: nn,
                            elements: ne,
                            dof_estimate: nn * 3,
                            theory_delta_mm: theory,
                            fem_delta_mm: Some(delta),
                            error_pct: Some(err),
                            solver: ccx.display().to_string(),
                        };
                        JobResponse {
                            id: id.clone(),
                            kind: "cantilever".to_string(),
                            status: "completed".to_string(),
                            message: format!("ccx finished; tip error {:.2}%", err),
                            result: Some(serde_json::to_value(&result).unwrap()),
                        }
                    }
                    None => JobResponse {
                        id: id.clone(),
                        kind: "cantilever".to_string(),
                        status: "failed".to_string(),
                        message: "ccx ran but no displacement block found in cantilever.dat".to_string(),
                        result: None,
                    },
                }
            }
            Ok(Ok(out)) => JobResponse {
                id: id.clone(),
                kind: "cantilever".to_string(),
                status: "failed".to_string(),
                message: format!(
                    "ccx exited with {}: {}",
                    out.status,
                    String::from_utf8_lossy(&out.stdout).chars().rev().take(500).collect::<String>()
                ),
                result: None,
            },
            Ok(Err(e)) => JobResponse {
                id: id.clone(),
                kind: "cantilever".to_string(),
                status: "failed".to_string(),
                message: format!("failed to spawn ccx: {}", e),
                result: None,
            },
            Err(_) => JobResponse {
                id: id.clone(),
                kind: "cantilever".to_string(),
                status: "failed".to_string(),
                message: "ccx timed out after 1800s".to_string(),
                result: None,
            },
        };
        store(&st2, finished).await;
    });

    (StatusCode::ACCEPTED, Json(job))
}

async fn get_job(
    State(st): State<AppState>,
    Path(id): Path<String>,
) -> Result<Json<JobResponse>, StatusCode> {
    if let Some(job) = st.jobs.lock().await.get(&id).cloned() {
        return Ok(Json(job));
    }
    // fall back to persisted JSON (survives server restart)
    let path = st.data_dir.join("jobs").join(format!("{}.json", id));
    if let Ok(text) = tokio::fs::read_to_string(&path).await {
        if let Ok(job) = serde_json::from_str::<JobResponse>(&text) {
            return Ok(Json(job));
        }
    }
    Err(StatusCode::NOT_FOUND)
}

#[tokio::main]
async fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--version" || a == "-V") {
        println!("vehicle-fea-server {}", VERSION);
        return;
    }
    let port: u16 = std::env::var("PORT").ok().and_then(|v| v.parse().ok()).unwrap_or(8731);
    let cores = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4);
    let threads: usize = std::env::var("THREADS")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or_else(|| cores.min(6));
    let data_dir = PathBuf::from(
        std::env::var("DATA_DIR").unwrap_or_else(|_| "vehicle-fea-data".to_string()),
    );
    let _ = std::fs::create_dir_all(data_dir.join("jobs"));

    let state = AppState {
        jobs: Arc::new(Mutex::new(HashMap::new())),
        counter: Arc::new(AtomicU64::new(0)),
        data_dir,
        threads,
    };

    let app = Router::new()
        .route("/health", get(health))
        .route("/jobs/loadcase", post(post_loadcase))
        .route("/jobs/cantilever", post(post_cantilever))
        .route("/jobs/{id}", get(get_job))
        .with_state(state);

    let addr = format!("0.0.0.0:{}", port);
    println!("vehicle-fea-server {} listening on {}", VERSION, addr);
    println!("ccx: {:?}", ccx_path());
    println!("gmsh: {:?}", gmsh_path());
    let listener = tokio::net::TcpListener::bind(&addr).await.expect("bind failed");
    axum::serve(listener, app).await.expect("server failed");
}

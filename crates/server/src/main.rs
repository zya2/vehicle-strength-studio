//! vehicle-fea-server: headless HTTP job server.
//!
//! Endpoints:
//!   GET  /health             -> solver availability + version
//!   GET  /materials          -> material profiles (built-in + MATERIALS_DIR files)
//!   GET  /vehicles           -> vehicle preset summaries
//!   POST /jobs/loadcase      -> load-case computation (synchronous, stored as job)
//!   POST /jobs/cantilever    -> C3D20 cantilever validation via CalculiX (async job)
//!   GET  /jobs/{id}          -> job status / result
//!
//! Config via environment: PORT (default 8731), CCX_PATH, GMSH_PATH,
//! THREADS (default: min(6, cores)), DATA_DIR (default ./vehicle-fea-data),
//! MATERIALS_DIR (default ./materials; *.json profiles override built-ins).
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
    materials: Arc<Vec<MaterialProfile>>,
}

/// Load material profiles: built-ins first, then `*.json` files from `dir`
/// (one profile object per file). A file profile with an existing id
/// overrides the built-in; new ids are appended. Invalid files are skipped
/// with a warning instead of taking the server down.
fn load_materials(dir: &std::path::Path) -> (Vec<MaterialProfile>, Vec<String>) {
    let mut warnings = Vec::new();
    let mut catalogue = builtin_materials();
    let entries = match std::fs::read_dir(dir) {
        Ok(e) => e,
        Err(_) => return (catalogue, warnings), // no dir: built-ins only
    };
    let mut files: Vec<PathBuf> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().map(|x| x == "json").unwrap_or(false))
        .collect();
    files.sort();
    for path in files {
        let parsed = std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|text| {
                serde_json::from_str::<MaterialProfile>(&text).map_err(|e| e.to_string())
            })
            .and_then(|p| p.validate().map(|_| p));
        match parsed {
            Ok(profile) => {
                if let Some(slot) = catalogue.iter_mut().find(|m| m.id == profile.id) {
                    *slot = profile;
                } else {
                    catalogue.push(profile);
                }
            }
            Err(e) => warnings.push(format!("{}: {}", path.display(), e)),
        }
    }
    (catalogue, warnings)
}

#[derive(serde::Serialize)]
struct VehiclePresetSummary {
    id: String,
    name: String,
    notes: String,
}

async fn get_materials(State(st): State<AppState>) -> Json<Vec<MaterialProfile>> {
    Json((*st.materials).clone())
}

async fn get_vehicles() -> Json<Vec<VehiclePresetSummary>> {
    Json(
        builtin_vehicle_presets()
            .into_iter()
            .map(|p| VehiclePresetSummary { id: p.id, name: p.name, notes: p.notes })
            .collect(),
    )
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
    let resolved = match req.resolve(&st.materials) {
        Ok(r) => r,
        Err(e) => {
            let job = JobResponse {
                id,
                kind: "loadcase".to_string(),
                status: "failed".to_string(),
                message: e,
                result: None,
            };
            return (StatusCode::UNPROCESSABLE_ENTITY, Json(store(&st, job).await));
        }
    };
    match compute_load_case(&resolved.vehicle, &resolved.hardpoints, &resolved.case) {
        Ok(mut result) => {
            // Traceability: the persisted job record carries the full
            // material profile and preset actually used.
            result.material_profile = Some(resolved.material.clone());
            result.vehicle_preset = resolved.vehicle_preset.clone();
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
    let material = match resolve_material(
        &st.materials,
        params.material_id.as_deref(),
        params.material.as_ref(),
    ) {
        Ok(m) => m,
        Err(e) => {
            let job = JobResponse {
                id,
                kind: "cantilever".to_string(),
                status: "failed".to_string(),
                message: e,
                result: None,
            };
            return (StatusCode::UNPROCESSABLE_ENTITY, Json(store(&st, job).await));
        }
    };
    let (inp, nn, ne) = cantilever_inp_with_material(&params, &material);
    let theory = cantilever_theory_delta_mm_for_e(material.youngs_modulus_mpa);
    let root_stress = cantilever_root_stress_mpa();
    let sf = safety_factor(&material, root_stress);
    let sf_note = if sf.is_some() {
        format!("safety factor {:.2} vs theoretical root stress", sf.unwrap())
    } else {
        "yield strength unknown: stress only, no safety factor".to_string()
    };

    let Some(ccx) = ccx_path() else {
        // Honest failure: no solver -> no FEM result. Never fabricate numbers.
        // (Theory-based root stress / safety factor are still reported.)
        let result = CantileverResult {
            nodes: nn,
            elements: ne,
            dof_estimate: nn * 3,
            theory_delta_mm: theory,
            fem_delta_mm: None,
            error_pct: None,
            solver: "none".to_string(),
            material_profile: Some(material.clone()),
            root_stress_mpa: root_stress,
            safety_factor: sf,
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
                            material_profile: Some(material.clone()),
                            root_stress_mpa: root_stress,
                            safety_factor: sf,
                        };
                        JobResponse {
                            id: id.clone(),
                            kind: "cantilever".to_string(),
                            status: "completed".to_string(),
                            message: format!("ccx finished; tip error {:.2}%; {}", err, sf_note),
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

    let materials_dir = PathBuf::from(
        std::env::var("MATERIALS_DIR").unwrap_or_else(|_| "materials".to_string()),
    );
    let (materials, mat_warnings) = load_materials(&materials_dir);
    for w in &mat_warnings {
        println!("material profile warning: {}", w);
    }

    let materials_count = materials.len();
    let state = AppState {
        jobs: Arc::new(Mutex::new(HashMap::new())),
        counter: Arc::new(AtomicU64::new(0)),
        data_dir,
        threads,
        materials: Arc::new(materials),
    };

    let app = Router::new()
        .route("/health", get(health))
        .route("/materials", get(get_materials))
        .route("/vehicles", get(get_vehicles))
        .route("/jobs/loadcase", post(post_loadcase))
        .route("/jobs/cantilever", post(post_cantilever))
        .route("/jobs/{id}", get(get_job))
        .with_state(state);

    let addr = format!("0.0.0.0:{}", port);
    println!("vehicle-fea-server {} listening on {}", VERSION, addr);
    println!("ccx: {:?}", ccx_path());
    println!("gmsh: {:?}", gmsh_path());
    println!("materials: {} profiles (dir: {})", materials_count, materials_dir.display());
    let listener = tokio::net::TcpListener::bind(&addr).await.expect("bind failed");
    axum::serve(listener, app).await.expect("server failed");
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "vehicle-fea-materials-test-{}-{}",
            std::process::id(),
            tag
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn missing_dir_yields_builtins_only() {
        let (mats, warnings) = load_materials(&PathBuf::from("/nonexistent-materials-dir-xyz"));
        assert_eq!(mats.len(), builtin_materials().len());
        assert!(warnings.is_empty());
    }

    #[test]
    fn file_profiles_override_and_extend() {
        let dir = temp_dir("override");
        // Override a7075-t6 yield, add a new unknown material, add one broken file.
        std::fs::write(
            dir.join("a7075-t6.json"),
            r#"{"id":"a7075-t6","name":"A7075-T6 (mill sheet)","temper":"T6",
                "youngs_modulus_mpa":71700.0,"poisson_ratio":0.33,
                "density_tonne_per_mm3":2.81e-9,"yield_strength_mpa":510.0,
                "ultimate_strength_mpa":580.0,"source":"mill sheet 2026-01"}"#,
        ).unwrap();
        std::fs::write(
            dir.join("mystery.json"),
            r#"{"id":"mystery-alloy","name":"未知合金","youngs_modulus_mpa":120000.0,
                "poisson_ratio":0.3,"density_tonne_per_mm3":4.5e-9,
                "yield_strength_mpa":null,"source":"to be measured"}"#,
        ).unwrap();
        std::fs::write(dir.join("broken.json"), "{not json").unwrap();
        std::fs::write(dir.join("ignored.txt"), "{}").unwrap();

        let (mats, warnings) = load_materials(&dir);
        assert_eq!(mats.len(), builtin_materials().len() + 1);
        let a = mats.iter().find(|m| m.id == "a7075-t6").unwrap();
        assert_eq!(a.yield_strength_mpa, Some(510.0));
        assert_eq!(a.source, "mill sheet 2026-01");
        let mystery = mats.iter().find(|m| m.id == "mystery-alloy").unwrap();
        assert!(mystery.yield_strength_mpa.is_none());
        assert_eq!(warnings.len(), 1);
        assert!(warnings[0].contains("broken.json"));
        let _ = std::fs::remove_dir_all(&dir);
    }
}

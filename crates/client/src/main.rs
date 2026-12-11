//! vehicle-fea-client: egui GUI client for the vehicle strength server.
//!
//! Features (v0.1): server health check, vehicle parameter inputs, LC1-LC5
//! load-case presets, results table, cantilever validation via the server.
//! STEP import / meshing / contour display are NOT implemented yet (Phase 1+);
//! the UI says so explicitly instead of pretending.
//!
//! Cross-platform: Windows (no console window in release) and Linux.

#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

use std::sync::mpsc::{channel, Receiver, Sender};
use vehicle_fea_common::*;

enum Msg {
    Health(Result<HealthResponse, String>),
    LoadCase(Result<JobResponse, String>),
    Cantilever(Result<JobResponse, String>),
}

struct App {
    server_url: String,
    status_line: String,
    health: Option<HealthResponse>,
    vehicle: VehicleParams,
    hardpoints: Hardpoints,
    selected_preset: usize,
    materials: Vec<MaterialProfile>,
    /// Index into `materials`; == materials.len() means custom input.
    selected_material: usize,
    custom_e: f64,
    custom_nu: f64,
    custom_density_g_cm3: f64,
    custom_yield_known: bool,
    custom_yield: f64,
    selected_case: usize,
    result: Option<LoadCaseResult>,
    cantilever: Option<JobResponse>,
    busy: bool,
    tx: Sender<Msg>,
    rx: Receiver<Msg>,
}

impl App {
    fn new() -> Self {
        let (tx, rx) = channel();
        Self {
            server_url: "http://127.0.0.1:8731".to_string(),
            status_line: "未接続".to_string(),
            health: None,
            vehicle: VehicleParams::default(),
            hardpoints: Hardpoints::default(),
            selected_preset: 0,
            materials: builtin_materials(),
            selected_material: 0,
            custom_e: 70000.0,
            custom_nu: 0.33,
            custom_density_g_cm3: 2.70,
            custom_yield_known: false,
            custom_yield: 300.0,
            selected_case: 0,
            result: None,
            cantilever: None,
            busy: false,
            tx,
            rx,
        }
    }

    fn apply_preset(&mut self, idx: usize) {
        let presets = builtin_vehicle_presets();
        if let Some(p) = presets.get(idx) {
            self.vehicle = p.vehicle.clone();
            self.hardpoints = p.hardpoints.clone();
            self.selected_preset = idx;
        }
    }

    /// (material_id, inline profile) for the current selection.
    fn material_selection(&self) -> (Option<String>, Option<MaterialProfile>) {
        if self.selected_material < self.materials.len() {
            (Some(self.materials[self.selected_material].id.clone()), None)
        } else {
            (None, Some(MaterialProfile {
                id: "custom".to_string(),
                name: "カスタム材料".to_string(),
                temper: None,
                youngs_modulus_mpa: self.custom_e,
                poisson_ratio: self.custom_nu,
                density_tonne_per_mm3: density_from_g_cm3(self.custom_density_g_cm3),
                yield_strength_mpa: if self.custom_yield_known { Some(self.custom_yield) } else { None },
                ultimate_strength_mpa: None,
                source: "user input (client)".to_string(),
                notes: String::new(),
            }))
        }
    }

    fn selected_material_label(&self) -> String {
        if self.selected_material < self.materials.len() {
            let m = &self.materials[self.selected_material];
            match m.yield_strength_mpa {
                Some(y) => format!("{}（降伏 {:.0} MPa）", m.name, y),
                None => format!("{}（降伏不明: 安全率なし）", m.name),
            }
        } else if self.custom_yield_known {
            format!("カスタム材料（降伏 {:.0} MPa）", self.custom_yield)
        } else {
            "カスタム材料（降伏不明: 安全率なし）".to_string()
        }
    }

    fn check_health(&mut self) {
        let url = format!("{}/health", self.server_url.trim_end_matches('/'));
        let tx = self.tx.clone();
        self.busy = true;
        std::thread::spawn(move || {
            let r = ureq::get(&url)
                .timeout(std::time::Duration::from_secs(5))
                .call()
                .map_err(|e| format!("接続失敗: {}", e))
                .and_then(|resp| resp.into_json::<HealthResponse>().map_err(|e| format!("応答解析失敗: {}", e)));
            let _ = tx.send(Msg::Health(r));
        });
    }

    fn run_loadcase(&mut self) {
        let cases = preset_cases();
        let case = cases[self.selected_case].clone();
        let presets = builtin_vehicle_presets();
        let (material_id, material) = self.material_selection();
        let req = LoadCaseRequest {
            vehicle: Some(self.vehicle.clone()),
            hardpoints: Some(self.hardpoints.clone()),
            case,
            vehicle_preset: presets.get(self.selected_preset).map(|p| p.id.clone()),
            material_id,
            material,
        };
        let url = format!("{}/jobs/loadcase", self.server_url.trim_end_matches('/'));
        let tx = self.tx.clone();
        self.busy = true;
        std::thread::spawn(move || {
            let r = ureq::post(&url)
                .timeout(std::time::Duration::from_secs(30))
                .send_json(serde_json::to_value(&req).unwrap())
                .map_err(|e| format!("送信失敗: {}", e))
                .and_then(|resp| resp.into_json::<JobResponse>().map_err(|e| format!("応答解析失敗: {}", e)));
            let _ = tx.send(Msg::LoadCase(r));
        });
    }

    fn run_cantilever(&mut self) {
        let url = format!("{}/jobs/cantilever", self.server_url.trim_end_matches('/'));
        let (material_id, material) = self.material_selection();
        let params = CantileverParams {
            nx: 20,
            ny: 4,
            nz: 4,
            threads: None,
            material_id,
            material,
        };
        let tx = self.tx.clone();
        self.busy = true;
        std::thread::spawn(move || {
            let r = ureq::post(&url)
                .timeout(std::time::Duration::from_secs(30))
                .send_json(serde_json::to_value(&params).unwrap())
                .map_err(|e| format!("送信失敗: {}", e))
                .and_then(|resp| resp.into_json::<JobResponse>().map_err(|e| format!("応答解析失敗: {}", e)));
            let _ = tx.send(Msg::Cantilever(r));
        });
    }

    fn poll(&mut self) {
        while let Ok(msg) = self.rx.try_recv() {
            self.busy = false;
            match msg {
                Msg::Health(Ok(h)) => {
                    self.status_line = format!(
                        "接続OK (server v{}, ccx: {}, gmsh: {}, threads: {})",
                        h.version,
                        if h.ccx_available { "あり" } else { "なし" },
                        if h.gmsh_available { "あり" } else { "なし" },
                        h.threads
                    );
                    if h.protocol != PROTOCOL_VERSION {
                        self.status_line.push_str(&format!(
                            " / 警告: プロトコル不一致 (server {}, client {})。両方を同じリリースに揃えてください",
                            h.protocol, PROTOCOL_VERSION
                        ));
                    }
                    self.health = Some(h);
                }
                Msg::Health(Err(e)) => {
                    self.status_line = e;
                    self.health = None;
                }
                Msg::LoadCase(Ok(job)) => {
                    if job.status == "completed" {
                        if let Some(v) = job.result {
                            match serde_json::from_value::<LoadCaseResult>(v) {
                                Ok(r) => {
                                    self.status_line = format!("{} 完了", r.case_name);
                                    self.result = Some(r);
                                }
                                Err(e) => self.status_line = format!("結果解析失敗: {}", e),
                            }
                        }
                    } else {
                        self.status_line = format!("ジョブ失敗: {}", job.message);
                    }
                }
                Msg::LoadCase(Err(e)) => self.status_line = e,
                Msg::Cantilever(Ok(job)) => {
                    self.status_line = format!("片持ち梁検証: {} ({})", job.status, job.message);
                    self.cantilever = Some(job);
                }
                Msg::Cantilever(Err(e)) => self.status_line = e,
            }
        }
    }
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.poll();
        if self.busy {
            ctx.request_repaint_after(std::time::Duration::from_millis(100));
        }
        egui::CentralPanel::default().show(ctx, |ui| {
            ui.heading("車両強度・負荷シミュレーション");
            ui.label("静的強度評価（Phase 0/1）。疲労評価・STEP取込・コンター表示は未実装です。");
            ui.separator();

            ui.horizontal(|ui| {
                ui.label("サーバーURL:");
                ui.text_edit_singleline(&mut self.server_url);
                if ui.button("接続確認").clicked() { self.check_health(); }
                if self.busy { ui.spinner(); }
            });
            ui.label(&self.status_line);
            ui.separator();

            ui.heading("車両パラメータ");
            let presets = builtin_vehicle_presets();
            ui.horizontal(|ui| {
                ui.label("車両プリセット:");
                let before = self.selected_preset;
                egui::ComboBox::from_id_salt("vehicle_preset")
                    .selected_text(&presets[self.selected_preset].name)
                    .show_ui(ui, |ui| {
                        for (i, p) in presets.iter().enumerate() {
                            ui.selectable_value(&mut self.selected_preset, i, &p.name);
                        }
                    });
                if self.selected_preset != before {
                    let idx = self.selected_preset;
                    self.apply_preset(idx);
                }
            });
            ui.label(&presets[self.selected_preset].notes);
            ui.label("プリセットは出発点です。数値は実車両の実測値に置き換えてください（編集可）。");
            egui::Grid::new("veh").num_columns(4).show(ui, |ui| {
                ui.label("車両質量 [kg]");
                ui.add(egui::DragValue::new(&mut self.vehicle.mass_kg).speed(1.0));
                ui.label("前軸配分 [-]");
                ui.add(egui::DragValue::new(&mut self.vehicle.front_frac).speed(0.01));
                ui.end_row();
                ui.label("重心高 [mm]");
                ui.add(egui::DragValue::new(&mut self.vehicle.cg_height_mm).speed(1.0));
                ui.label("ホイールベース [mm]");
                ui.add(egui::DragValue::new(&mut self.vehicle.wheelbase_mm).speed(1.0));
                ui.end_row();
                ui.label("前トレッド [mm]");
                ui.add(egui::DragValue::new(&mut self.vehicle.track_front_mm).speed(1.0));
                ui.label("後トレッド [mm]");
                ui.add(egui::DragValue::new(&mut self.vehicle.track_rear_mm).speed(1.0));
                ui.end_row();
                ui.label("タイヤ有効半径 [mm]");
                ui.add(egui::DragValue::new(&mut self.vehicle.tire_radius_mm).speed(1.0));
                ui.label("タイヤμ上限 [-]");
                ui.add(egui::DragValue::new(&mut self.vehicle.mu_tire).speed(0.05));
                ui.end_row();
            });
            ui.separator();

            ui.heading("材料");
            ui.horizontal(|ui| {
                ui.label("材料プロファイル:");
                let selected_text = if self.selected_material < self.materials.len() {
                    self.materials[self.selected_material].name.clone()
                } else {
                    "カスタム".to_string()
                };
                egui::ComboBox::from_id_salt("material")
                    .selected_text(selected_text)
                    .show_ui(ui, |ui| {
                        for (i, m) in self.materials.iter().enumerate() {
                            ui.selectable_value(&mut self.selected_material, i, &m.name);
                        }
                        let custom_idx = self.materials.len();
                        ui.selectable_value(&mut self.selected_material, custom_idx, "カスタム");
                    });
            });
            if self.selected_material < self.materials.len() {
                let m = &self.materials[self.selected_material];
                ui.label(format!(
                    "E={:.0} MPa / ν={:.2} / 密度={:.2} g/cm³ / 出典: {}",
                    m.youngs_modulus_mpa, m.poisson_ratio, m.density_g_cm3(), m.source
                ));
                if !m.notes.is_empty() {
                    ui.label(&m.notes);
                }
            } else {
                egui::Grid::new("custom_mat").num_columns(4).show(ui, |ui| {
                    ui.label("ヤング率 E [MPa]");
                    ui.add(egui::DragValue::new(&mut self.custom_e).speed(100.0));
                    ui.label("ポアソン比 ν [-]");
                    ui.add(egui::DragValue::new(&mut self.custom_nu).speed(0.01));
                    ui.end_row();
                    ui.label("密度 [g/cm³]");
                    ui.add(egui::DragValue::new(&mut self.custom_density_g_cm3).speed(0.05));
                    ui.checkbox(&mut self.custom_yield_known, "降伏強度が分かっている");
                    ui.end_row();
                    if self.custom_yield_known {
                        ui.label("降伏強度 [MPa]");
                        ui.add(egui::DragValue::new(&mut self.custom_yield).speed(1.0));
                        ui.end_row();
                    }
                });
                ui.label("降伏強度が不明な材料は応力のみ表示され、安全率は出ません。");
            }
            ui.label(format!("選択中: {}", self.selected_material_label()));
            ui.separator();

            ui.heading("荷重ケース");
            let cases = preset_cases();
            ui.horizontal(|ui| {
                for (i, c) in cases.iter().enumerate() {
                    if ui.selectable_label(self.selected_case == i, &c.id).clicked() {
                        self.selected_case = i;
                    }
                }
                if ui.button("サーバーで計算").clicked() { self.run_loadcase(); }
            });
            ui.label(&cases[self.selected_case].name);

            if let Some(r) = &self.result {
                ui.separator();
                ui.heading("結果");
                ui.label(format!(
                    "接地点力 Fx={:.0} Fy={:.0} Fz={:.0} N / μ使用={:.2} (上限 {:.2}{})",
                    r.contact_n[0], r.contact_n[1], r.contact_n[2], r.mu_used, r.mu_limit,
                    if r.mu_exceeded { " 超過!" } else { "" }
                ));
                egui::Grid::new("legs").striped(true).show(ui, |ui| {
                    ui.label("部材"); ui.label("軸力 [N]"); ui.label("引張/圧縮"); ui.label("横力 [N]");
                    ui.end_row();
                    for leg in &r.legs {
                        ui.label(&leg.name);
                        ui.label(format!("{:.0}", leg.axial_n));
                        ui.label(if leg.axial_n >= 0.0 { "引張" } else { "圧縮" });
                        ui.label(format!("{:.0}", leg.transverse_n));
                        ui.end_row();
                    }
                });
                ui.label(format!(
                    "UBJ反力 [{:.0}, {:.0}, {:.0}] N / LBJ反力 [{:.0}, {:.0}, {:.0}] N",
                    r.ubj_on_upright_n[0], r.ubj_on_upright_n[1], r.ubj_on_upright_n[2],
                    r.lbj_on_upright_n[0], r.lbj_on_upright_n[1], r.lbj_on_upright_n[2]
                ));
                if r.brake_torque_nm > 0.0 {
                    ui.label(format!(
                        "ブレーキトルク {:.0} Nm / キャリパー力(r=90mm) {:.0} N",
                        r.brake_torque_nm, r.caliper_force_n_at_90mm
                    ));
                }
                ui.label(format!(
                    "釣合い残差: F={:.2e} N, M={:.2e} Nmm",
                    r.residual_force_n, r.residual_moment_nmm
                ));
                if let Some(m) = &r.material_profile {
                    ui.label(match m.yield_strength_mpa {
                        Some(y) => format!("材料: {}（降伏 {:.0} MPa）", m.name, y),
                        None => format!("材料: {}（降伏不明: 安全率なし、応力のみ）", m.name),
                    });
                }
                if let Some(p) = &r.vehicle_preset {
                    ui.label(format!("車両プリセット: {}", p));
                }
            }

            ui.separator();
            ui.heading("検証（片持ち梁）");
            if ui.button("片持ち梁検証を実行").clicked() { self.run_cantilever(); }
            if let Some(job) = &self.cantilever {
                ui.label(format!("状態: {}", job.status));
                ui.label(&job.message);
                if let Some(v) = &job.result {
                    if let Ok(cr) = serde_json::from_value::<CantileverResult>(v.clone()) {
                        ui.label(format!(
                            "要素数 {} / 理論たわみ {:.4} mm / FEM {} / 誤差 {}",
                            cr.elements,
                            cr.theory_delta_mm,
                            cr.fem_delta_mm.map(|d| format!("{:.4} mm", d)).unwrap_or_else(|| "未計算".into()),
                            cr.error_pct.map(|e| format!("{:.2}%", e)).unwrap_or_else(|| "-".into())
                        ));
                        if let Some(m) = &cr.material_profile {
                            ui.label(format!("材料: {}", m.name));
                        }
                        ui.label(format!(
                            "根元応力（理論）{:.1} MPa / 安全率 {}",
                            cr.root_stress_mpa,
                            cr.safety_factor
                                .map(|sf| format!("{:.2}", sf))
                                .unwrap_or_else(|| "なし（降伏不明）".into())
                        ));
                    }
                }
            }
        });
    }
}

/// Load a Japanese-capable system font if one exists; fall back to egui's
/// default fonts (Japanese glyphs may then be missing, but the app still runs).
fn install_japanese_font(ctx: &egui::Context) {
    let candidates: &[&str] = &[
        "C:\\Windows\\Fonts\\YuGothM.ttc",
        "C:\\Windows\\Fonts\\meiryo.ttc",
        "C:\\Windows\\Fonts\\msgothic.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ];
    for path in candidates {
        if let Ok(bytes) = std::fs::read(path) {
            let mut fonts = egui::FontDefinitions::default();
            fonts.font_data.insert(
                "jp".to_owned(),
                egui::FontData::from_owned(bytes).into(),
            );
            fonts.families.entry(egui::FontFamily::Proportional)
                .or_default()
                .insert(0, "jp".to_owned());
            fonts.families.entry(egui::FontFamily::Monospace)
                .or_default()
                .insert(0, "jp".to_owned());
            ctx.set_fonts(fonts);
            return;
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--version" || a == "-V") {
        println!("vehicle-fea-client {}", VERSION);
        return;
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default().with_inner_size([860.0, 720.0]),
        ..Default::default()
    };
    let _ = eframe::run_native(
        "vehicle-strength-studio",
        options,
        Box::new(|cc| {
            install_japanese_font(&cc.egui_ctx);
            Ok(Box::new(App::new()))
        }),
    );
}

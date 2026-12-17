/**
 * app.js — 页面 2 (/) 赛博朋克 3D 点云建模与精密测量工作站主控逻辑
 *   - 严格区分渲染 FPS 与真实数据流帧率 (fid 去重)
 *   - 诚实模式水印 (SIM / PHOTO_SCAN / LIVE_COM9 / LIVE_UDP / REC / REPLAY)
 *   - 完整支持多目标 Top-4、视差平面残差、可靠性门禁、REC/REPLAY 与实测 CSV/.PLY 导出
 */

let viewport3D = null;
let ws = null;
let glFrames = 0;
let glFps = 60;
let glFpsTs = performance.now();
let replayIdx = 0;

function initApp() {
    viewport3D = new Open3DWebGLViewport(
        document.getElementById("glCanvas"),
        document.getElementById("glOverlay")
    );

    function rafLoop(now) {
        viewport3D.render();
        glFrames++;
        if (now - glFpsTs >= 600) {
            glFps = Math.round(glFrames * 1000 / (now - glFpsTs));
            glFrames = 0;
            glFpsTs = now;
            document.getElementById("fpsStatus").textContent =
                `${viewport3D.pointCount.toLocaleString()} PTS · RENDER ${glFps} FPS`;
        }
        requestAnimationFrame(rafLoop);
    }
    requestAnimationFrame(rafLoop);

    bindControls();
    connectWS();
}

function connectWS() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    ws = new WebSocket(`${proto}://${location.host}/ws/stream`);
    ws.onmessage = (ev) => {
        const msg = JSON.parse(ev.data);
        if (msg.type === "frame") {
            applyFrame(msg);
        } else if (msg.type === "com9_heartbeat") {
            const mc = document.getElementById("vpChipMotion");
            if (msg.scene_changed) {
                mc.textContent = `OV5640 检测到物体移动! (Δ${msg.delta_pct}%) · 按板卡 RST 刷新 3D`;
                mc.className = "vp-chip danger";
                document.getElementById("mMotion").textContent = `OV5640 Δ${msg.delta_pct}%`;
                document.getElementById("mMotion").style.color = "#ff006e";
                setScanMsg(`盘古 200 OV5640 检测到画面移动 (ΔGSUM=${msg.delta_pct}%) · 按板卡 RST(C22) 抓取新 3D 帧！`);
            } else {
                mc.textContent = `COM9 LIVE // GSUM=${msg.gsum} (Δ${msg.delta_pct}%)`;
                mc.className = "vp-chip mag";
            }
        } else if (msg.type === "error" || msg.type === "status") {
            setScanMsg(msg.message, msg.type === "error");
        }
    };
    ws.onclose = () => setTimeout(connectWS, 1000);
}

function sendWS(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify(obj));
    }
}

function setScanMsg(txt, isErr = false) {
    const el = document.getElementById("scanMsg");
    el.textContent = txt;
    el.style.color = isErr ? "#ff006e" : "#00f0ff";
}

function b64ToUint8(b64) {
    const bin = atob(b64);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
}

function applyFrame(msg) {
    document.getElementById("srcPill").textContent = msg.source_label || msg.source;

    const mb = msg.mode_badge || "SIM";
    const badge = document.getElementById("modeBadge");
    badge.textContent = mb;
    badge.className = "mode-badge" + (
        mb.includes("REC") ? " rec" :
        mb.includes("LIVE") ? " live" :
        mb.includes("PHOTO") ? " photo" : ""
    );

    document.getElementById("vpChipRes").textContent =
        `RES: ${msg.width}×${msg.height} // f=${Math.round(msg.fx || 0)} B=${Math.round(msg.baseline_mm || 0)}mm`;

    const ga = msg.radar ? msg.radar.global_alert : 0;
    const alMap = { 0: "CLEAR", 1: "WARN", 2: "DANGER", 3: "UNKNOWN" };
    const alChip = document.getElementById("vpChipAlert");
    alChip.textContent = `RADAR: ${alMap[ga] || "CLEAR"} (${Math.round((msg.radar && msg.radar.min_z_mm) || 0)}mm)`;
    alChip.className = "vp-chip " + (ga >= 2 ? "danger" : "mag");

    if (msg.plane_disp_meta) {
        document.getElementById("vpChipPlane").textContent =
            `PLANE Q16: A=${msg.plane_disp_meta.A_q16} B=${msg.plane_disp_meta.B_q16} σd=${msg.plane_disp_meta.sigma_d_px.toFixed(3)}px`;
    }

    if (msg.points_f32_b64) {
        const u8 = b64ToUint8(msg.points_f32_b64);
        const f32 = new Float32Array(u8.buffer);
        viewport3D.updateScene(f32, msg);
    } else {
        viewport3D.updateScene(null, msg);
    }

    const m = msg.meas;
    const relEl = document.getElementById("relPill");
    if (m) {
        document.getElementById("mL").textContent = `${m.L_mm.toFixed(1)} mm`;
        document.getElementById("mW").textContent = `${m.W_mm.toFixed(1)} mm`;
        document.getElementById("mH").textContent = `${m.H_mm.toFixed(1)} mm`;
        document.getElementById("mVol").textContent = `${m.volume_cm3.toFixed(1)} cm³`;
        const yawTag = m.yaw_ambiguous ? `${m.yaw_deg.toFixed(0)}°(方)` : `${m.yaw_deg.toFixed(1)}°`;
        document.getElementById("mZ").textContent = `${Math.round(m.centroid_mm[2])} mm / ${yawTag}`;
        const ok = m.reliable !== false;
        relEl.textContent = ok ? "RELIABLE" : (m.fail_reason || "LOW_CONF");
        relEl.className = "rel-pill" + (ok ? "" : " warn");
    } else {
        document.getElementById("mL").textContent = "-- mm";
        document.getElementById("mW").textContent = "-- mm";
        document.getElementById("mH").textContent = "-- mm";
        document.getElementById("mVol").textContent = "-- cm³";
        const z = msg.crosshair && msg.crosshair.z_mm > 0 ? `${Math.round(msg.crosshair.z_mm)} mm` : "-- mm";
        document.getElementById("mZ").textContent = `${z} / --°`;
        relEl.textContent = "NO TARGET";
        relEl.className = "rel-pill warn";
    }

    const sigTxt = msg.plane_disp_meta ? `${msg.plane_disp_meta.sigma_d_px.toFixed(3)}px` : "--";
    document.getElementById("mPlane").textContent = `${sigTxt} / ${(msg.table_inlier_pct || 0).toFixed(0)}%`;
    document.getElementById("mPts").textContent =
        `${(msg.point_count || 0).toLocaleString()} / INV ${(msg.invalid_pct || 0).toFixed(1)}%`;
    const nObj = (msg.multi_objects || []).length;
    document.getElementById("mMulti").textContent = `${nObj} 目标 // ${alMap[ga] || "CLEAR"}`;

    const mot = msg.motion;
    const mc = document.getElementById("vpChipMotion");
    const mMot = document.getElementById("mMotion");
    if (mot && mot.detected) {
        mc.textContent = `${mot.status} · ${Math.round(mot.speed_mm_s)}mm/s`;
        mc.className = "vp-chip danger";
        mMot.textContent = `${mot.direction} · ${Math.round(mot.speed_mm_s)}mm/s`;
        mMot.style.color = "#ff006e";
    } else {
        mc.textContent = mot ? `MOTION: ${mot.direction}` : "MOTION: ARMED";
        mc.className = "vp-chip";
        mMot.textContent = mot ? `${mot.direction} (${mot.motion_pct}%)` : "STATIONARY";
        mMot.style.color = "#00ff9c";
    }

    if (msg.stereo_pair_jpg_b64) {
        const wrap = document.getElementById("dualPairWrap");
        const img = document.getElementById("dualPairImg");
        const meta = document.getElementById("dualPairMeta");
        if (wrap && img) {
            wrap.style.display = "block";
            img.src = "data:image/jpeg;base64," + msg.stereo_pair_jpg_b64;
            const da = msg.dual_align || {};
            meta.textContent = `DUAL OV5640 · ${da.swapped ? "CAM2=L/CAM1=R" : "CAM1=L/CAM2=R"} · dy=${da.dy || 0}px · NCC=${(da.ncc || 0).toFixed(2)} · ${msg.fps ? msg.fps + " FPS" : "LIVE"}`;
        }
    }

    if (msg.scan_elapsed_ms) {
        setScanMsg(`DEPTH+3D SOLVED (${msg.scan_elapsed_ms.toFixed(0)} ms) // 副屏已同步`);
    }
}

function bindControls() {
    const fileL = document.getElementById("fileLeft");
    const fileR = document.getElementById("fileRight");
    const updateFileNames = () => {
        const ln = fileL.files[0] ? fileL.files[0].name : "未选左图";
        const rn = fileR.files[0] ? fileR.files[0].name : "未选右图";
        document.getElementById("fileNames").textContent = `L: ${ln} | R: ${rn}`;
    };
    fileL.addEventListener("change", updateFileNames);
    fileR.addEventListener("change", updateFileNames);

    document.getElementById("btnScanUpload").addEventListener("click", async () => {
        if (!fileL.files[0] || !fileR.files[0]) {
            setScanMsg("请先分别选择左目和右目两张真实图片！", true);
            return;
        }
        setScanMsg("正在运行双目深度估计与 3D 建模...");
        const fd = new FormData();
        fd.append("left", fileL.files[0]);
        fd.append("right", fileR.files[0]);
        fd.append("fx", document.getElementById("inFx").value || "640");
        fd.append("baseline_mm", document.getElementById("inBl").value || "60");
        fd.append("engine", document.getElementById("inEngine").value || "omnistereo");
        try {
            const resp = await fetch("/api/scan_upload", { method: "POST", body: fd });
            const data = await resp.json();
            if (!resp.ok) setScanMsg(data.error || "解算失败", true);
            else applyFrame(data);
        } catch (e) {
            setScanMsg("上传失败: " + e, true);
        }
    });

    // 2. 盘古 200 双目 OV5640 实时 921600 串口 3D 重建 & 极线校准
    let com9On = false;
    const btnCom9 = document.getElementById("btnCom9Live");

    btnCom9.addEventListener("click", async () => {
        const nextAct = com9On ? "stop" : "start";
        const eng = document.getElementById("inEngine") ? document.getElementById("inEngine").value : "sgbm";
        const resp = await fetch("/api/com9_stream", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ action: nextAct, port: "COM9", baud: 921600, engine: eng === "omnistereo" ? "omnistereo" : "sgbm" }),
        });
        const d = await resp.json();
        com9On = !!d.running;
        btnCom9.classList.toggle("running", com9On);
        btnCom9.textContent = com9On ? "■ 停止盘古200双目流" : "盘古200 双目实时3D";
        if (!com9On) setScanMsg("已停止盘古 200 COM9 实时双目流并释放串口");
    });

    const callDualAlign = async (act) => {
        const eng = document.getElementById("inEngine") ? document.getElementById("inEngine").value : "sgbm";
        const resp = await fetch("/api/dual_align", {
            method: "POST",
            headers: { "Content-Type": "application/json" },
            body: JSON.stringify({ action: act, engine: eng === "omnistereo" ? "omnistereo" : "sgbm" }),
        });
        const d = await resp.json();
        setScanMsg(`双目极线对齐已更新: ${d.swapped ? "CAM2=L/CAM1=R" : "CAM1=L/CAM2=R"} · dy=${d.dy}px · 引擎=${d.engine.toUpperCase()}`);
    };
    document.getElementById("btnDualAuto").addEventListener("click", () => callDualAlign("auto"));
    document.getElementById("btnDualSwap").addEventListener("click", () => callDualAlign("swap"));
    document.getElementById("btnDualDyM").addEventListener("click", () => callDualAlign("dy_down"));
    document.getElementById("btnDualDyP").addEventListener("click", () => callDualAlign("dy_up"));

    document.getElementById("btnBoardCached").addEventListener("click", async () => {
        setScanMsg("正在载入真板 COM9 缓存帧...");
        try {
            const resp = await fetch("/api/board_capture", {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify({ live: false, port: "COM9" }),
            });
            const data = await resp.json();
            if (!resp.ok) setScanMsg(data.error || "抓拍失败", true);
            else {
                applyFrame(data);
                setScanMsg("已加载盘古 200 真板缓存帧 // 副屏已同步");
            }
        } catch (e) {
            setScanMsg("加载异常: " + e, true);
        }
    });

    document.getElementById("btnDemoBoxes").addEventListener("click", () => {
        com9On = false;
        btnCom9.classList.remove("running");
        btnCom9.textContent = "盘古200 双目实时3D";
        const wrap = document.getElementById("dualPairWrap");
        if (wrap) wrap.style.display = "none";
        sendWS({ action: "set_source", source: "demo_boxes" });
        setScanMsg("已切换至离线双箱样张 [SIM]");
    });
    document.getElementById("btnFpgaUdp").addEventListener("click", () => {
        com9On = false;
        btnCom9.classList.remove("running");
        btnCom9.textContent = "盘古200 双目实时3D";
        sendWS({ action: "set_source", source: "fpga_udp" });
    });

    // REC / REPLAY
    document.getElementById("btnRec").addEventListener("click", async () => {
        const resp = await fetch("/api/record_toggle", { method: "POST" });
        const d = await resp.json();
        const btn = document.getElementById("btnRec");
        btn.classList.toggle("active", d.recording);
        btn.textContent = d.recording ? `● REC (${d.rec_count})` : "● REC";
        setScanMsg(d.recording ? `录制已开启 (已缓存 ${d.rec_count} 帧)` : `录制已停止 (共 ${d.rec_count} 帧)`);
    });
    document.getElementById("btnReplay").addEventListener("click", async () => {
        const resp = await fetch(`/api/replay_frame?idx=${replayIdx++}`);
        const d = await resp.json();
        if (!resp.ok) setScanMsg(d.error || "回放失败", true);
        else {
            applyFrame(d);
            setScanMsg(`REPLAY 回放帧 #${replayIdx}`);
        }
    });

    // Scene Tree
    document.getElementById("chkCloud").addEventListener("change", (e) => { viewport3D.showCloud = e.target.checked; });
    document.getElementById("chkBBox").addEventListener("change", (e) => { viewport3D.showBBox = e.target.checked; viewport3D.uploadLines(); });
    document.getElementById("chkGrid").addEventListener("change", (e) => { viewport3D.showGrid = e.target.checked; viewport3D.uploadLines(); });

    document.querySelectorAll(".seg-btn").forEach((btn) => {
        btn.addEventListener("click", () => {
            document.querySelectorAll(".seg-btn").forEach((b) => b.classList.remove("active"));
            btn.classList.add("active");
            viewport3D.colorMode = parseInt(btn.dataset.cmode, 10);
        });
    });

    document.getElementById("slPtSize").addEventListener("input", (e) => {
        viewport3D.pointSize = parseFloat(e.target.value);
        document.getElementById("lblPtSize").textContent = viewport3D.pointSize.toFixed(1);
    });
    document.getElementById("slSlice").addEventListener("input", (e) => {
        viewport3D.hSliceRatio = parseFloat(e.target.value);
        document.getElementById("lblSlice").textContent = `${Math.round(viewport3D.hSliceRatio * 100)}%`;
    });

    document.querySelectorAll(".vp-btn").forEach((btn) => {
        btn.addEventListener("click", () => {
            const p = btn.dataset.preset;
            if (p === "spin") {
                const on = viewport3D.setPreset("spin");
                btn.classList.toggle("active", on);
            } else {
                document.querySelectorAll(".vp-btn").forEach((b) => b.classList.remove("active"));
                if (p !== "reset") btn.classList.add("active");
                else document.querySelector('.vp-btn[data-preset="iso"]').classList.add("active");
                viewport3D.setPreset(p);
            }
        });
    });

    document.getElementById("btnExportPly").addEventListener("click", () => { window.location.href = "/api/export_ply"; });
    document.getElementById("btnExportCsv").addEventListener("click", () => { window.location.href = "/api/export_csv"; });
    document.getElementById("btnSnapshot").addEventListener("click", () => {
        const a = document.createElement("a");
        a.download = `omnistereo_pg200_3d_${Date.now()}.png`;
        a.href = document.getElementById("glCanvas").toDataURL("image/png");
        a.click();
    });

    document.getElementById("btnRecalib").addEventListener("click", async () => {
        const out = document.getElementById("calibOut");
        out.textContent = "正在执行 0x10 压缩 LUT 离线环回自检...";
        try {
            const resp = await fetch("/api/recalibrate", { method: "POST" });
            const d = await resp.json();
            out.textContent = `离线环回自检 PASS (127.0.0.1) · RMS=${d.stereo_rms.toFixed(3)}px · 残差=${d.vert_res_mean.toFixed(3)}px · ${d.lut_bytes}B`;
        } catch (e) {
            out.textContent = "标定失败: " + e;
        }
    });
}

window.addEventListener("DOMContentLoaded", initApp);

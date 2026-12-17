/**
 * monitor.js — 页面 1 (/monitor) 赛博朋克 2x2 战术深度监控引擎
 *   与主屏 (/) 实时共享 WebSocket 帧与准星锁点; 诚实区分 SIM/PHOTO_SCAN/LIVE_COM9/LIVE_UDP/REC/REPLAY
 */

let ws = null;
let latestFrame = null;
let radarSweepAngle = Math.PI;
const leftImg = new Image();
const depthImg = new Image();

function connectWS() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    ws = new WebSocket(`${proto}://${location.host}/ws/stream`);
    ws.onmessage = (ev) => {
        const msg = JSON.parse(ev.data);
        if (msg.type === "frame") {
            latestFrame = msg;
            onFrame(msg);
        } else if (msg.type === "com9_heartbeat") {
            const hbTag = msg.scene_changed
                ? `COM9 检测到物体移动! (Δ${msg.delta_pct}%) · 按板卡 RST 抓新 3D 帧`
                : `COM9 LIVE HEARTBEAT · GSUM=${msg.gsum} (Δ${msg.delta_pct}%)`;
            document.getElementById("monSrc").textContent = hbTag;
            if (msg.scene_changed) {
                document.getElementById("q0Meta").textContent = `OV5640 MOTION Δ${msg.delta_pct}%`;
            }
        }
    };
    ws.onclose = () => setTimeout(connectWS, 1000);
}

function onFrame(msg) {
    const fpsStr = (msg.fps !== null && msg.fps !== undefined) ? `${msg.fps.toFixed(1)} FPS` : "SNAPSHOT";
    const syncStr = (msg.sync_err_lines !== null && msg.sync_err_lines !== undefined) ? `SYNC ${msg.sync_err_lines}L` : "SYNC N/A";
    document.getElementById("monTitle").textContent =
        `FPGA REAL-TIME STEREO DEPTH ENGINE - ${msg.width}×${msg.height} @ ${fpsStr}`;
    document.getElementById("monSrc").textContent =
        `${msg.source_label || msg.source} // ${syncStr}`;

    const badge = document.getElementById("monBadge");
    const mb = msg.mode_badge || "SIM";
    badge.textContent = mb;
    badge.className = "mode-watermark" + (
        mb.includes("REC") ? " rec" :
        mb.includes("LIVE") ? " live" :
        mb.includes("PHOTO") ? " photo" : ""
    );

    const ga = msg.radar ? msg.radar.global_alert : 0;
    const led = document.getElementById("monLed");
    led.className = "mon-led" + (ga === 2 ? " danger" : ga === 1 ? " warn" : ga === 3 ? " unknown" : "");

    const nObj = (msg.ccl_targets || []).length;
    const detTag = msg.yolo_enabled ? "YOLOv8+DEPTH" : "DEPTH-CCL";
    const mot = msg.motion;
    if (mot && mot.detected) {
        document.getElementById("q0Meta").textContent = `${detTag} // ${mot.status} · ${Math.round(mot.speed_mm_s)}mm/s`;
    } else {
        document.getElementById("q0Meta").textContent = nObj > 0 ? `${detTag} // TOP-${nObj} LOCKED` : `${detTag} // SCANNING`;
    }
    document.getElementById("q1Meta").textContent = `TURBO // INV ${(msg.invalid_pct || 0).toFixed(1)}%`;
    const alertTxt = ga === 2 ? "DANGER" : ga === 1 ? "WARN" : ga === 3 ? "UNKNOWN" : "CLEAR";
    const minZ = msg.radar ? Math.round(msg.radar.min_z_mm) : 0;
    document.getElementById("q3Meta").textContent = `${alertTxt} // MIN ${minZ}mm`;

    if (msg.left_jpg_b64) {
        leftImg.onload = () => drawQ0(msg);
        leftImg.src = "data:image/jpeg;base64," + msg.left_jpg_b64;
    }
    if (msg.depth_png_b64) {
        depthImg.onload = () => drawQ1(msg);
        depthImg.src = "data:image/png;base64," + msg.depth_png_b64;
    }
    drawQ2Crosshair(msg);
    drawQ3Radar(msg);
}

function fitCanvas(cvs) {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = cvs.getBoundingClientRect();
    const w = Math.max(10, Math.floor(rect.width * dpr));
    const h = Math.max(10, Math.floor(rect.height * dpr));
    if (cvs.width !== w || cvs.height !== h) {
        cvs.width = w; cvs.height = h;
    }
    return { w, h, dpr };
}

function drawImageContain(ctx, img, cw, ch) {
    const iw = img.naturalWidth || 1, ih = img.naturalHeight || 1;
    const scale = Math.min(cw / iw, ch / ih);
    const dw = iw * scale, dh = ih * scale;
    const ox = (cw - dw) * 0.5, oy = (ch - dh) * 0.5;
    ctx.fillStyle = "#03060d";
    ctx.fillRect(0, 0, cw, ch);
    ctx.drawImage(img, ox, oy, dw, dh);
    return { ox, oy, dw, dh, scale };
}

function drawCyberBracket(ctx, x, y, w, h, color, len, lw) {
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    ctx.shadowColor = color;
    ctx.shadowBlur = 8;
    const L = Math.min(len, w * 0.35, h * 0.35);
    ctx.beginPath();
    ctx.moveTo(x, y + L); ctx.lineTo(x, y); ctx.lineTo(x + L, y);
    ctx.moveTo(x + w - L, y); ctx.lineTo(x + w, y); ctx.lineTo(x + w, y + L);
    ctx.moveTo(x, y + h - L); ctx.lineTo(x, y + h); ctx.lineTo(x + L, y + h);
    ctx.moveTo(x + w - L, y + h); ctx.lineTo(x + w, y + h); ctx.lineTo(x + w, y + h - L);
    ctx.stroke();
    ctx.shadowBlur = 0;
}

// Q0 (左上): 真实左目 RGB + TOP-4 赛博四角锁定框 + 距离标签
function drawQ0(msg) {
    const cvs = document.getElementById("q0Canvas");
    const { w, h, dpr } = fitCanvas(cvs);
    const ctx = cvs.getContext("2d");
    const box = drawImageContain(ctx, leftImg, w, h);
    cvs._imgBox = box;

    const colors = ["#00f0ff", "#ff006e", "#ffb800", "#00ff9c"];
    if (msg.ccl_targets && msg.ccl_targets.length) {
        msg.ccl_targets.forEach((t, idx) => {
            const [x0, y0, x1, y1] = t.bbox;
            const rx = box.ox + x0 * box.scale;
            const ry = box.oy + y0 * box.scale;
            const rw = (x1 - x0) * box.scale;
            const rh = (y1 - y0) * box.scale;
            const col = colors[idx % colors.length];
            ctx.fillStyle = idx === 0 ? "rgba(0,240,255,0.06)" : "rgba(255,0,110,0.05)";
            ctx.fillRect(rx, ry, rw, rh);
            drawCyberBracket(ctx, rx, ry, rw, rh, col, 18 * dpr, Math.max(2, 2.2 * dpr));

            const lbl = t.label ? t.label : `ID-0${t.id || (idx + 1)}`;
            const tag = `${lbl} · ${Math.round(t.z_mm)}mm`;
            ctx.font = `700 ${Math.round(10.5 * dpr)}px "Consolas", monospace`;
            const tw = ctx.measureText(tag).width + 10 * dpr;
            ctx.fillStyle = "rgba(3,6,13,0.84)";
            ctx.fillRect(rx, Math.max(24 * dpr, ry - 18 * dpr), tw, 16 * dpr);
            ctx.fillStyle = col;
            ctx.textBaseline = "middle";
            ctx.fillText(tag, rx + 5 * dpr, Math.max(24 * dpr, ry - 18 * dpr) + 8 * dpr);
        });
    }
    // 实时运动检测霓虹品红动态锁定框 (MOTION LOCK)
    if (msg.motion && msg.motion.detected && msg.motion.boxes && msg.motion.boxes.length) {
        msg.motion.boxes.forEach((mb, midx) => {
            const [x0, y0, x1, y1] = mb.bbox;
            const rx = box.ox + x0 * box.scale;
            const ry = box.oy + y0 * box.scale;
            const rw = (x1 - x0) * box.scale;
            const rh = (y1 - y0) * box.scale;
            ctx.fillStyle = "rgba(255, 0, 110, 0.14)";
            ctx.fillRect(rx, ry, rw, rh);
            ctx.setLineDash([6 * dpr, 4 * dpr]);
            ctx.strokeStyle = "#ff006e";
            ctx.lineWidth = Math.max(2, 2.2 * dpr);
            ctx.strokeRect(rx, ry, rw, rh);
            ctx.setLineDash([]);
            if (midx === 0) {
                const mtag = `MOTION: ${msg.motion.direction} (${Math.round(msg.motion.speed_mm_s)}mm/s)`;
                ctx.font = `800 ${Math.round(11 * dpr)}px "Consolas", monospace`;
                const tw = ctx.measureText(mtag).width + 12 * dpr;
                ctx.fillStyle = "rgba(255, 0, 110, 0.90)";
                ctx.fillRect(rx, Math.min(h - 20 * dpr, ry + rh + 2 * dpr), tw, 17 * dpr);
                ctx.fillStyle = "#ffffff";
                ctx.textBaseline = "middle";
                ctx.fillText(mtag, rx + 6 * dpr, Math.min(h - 20 * dpr, ry + rh + 2 * dpr) + 8.5 * dpr);
            }
        });
    }
    if (msg.crosshair) {
        const cx = box.ox + msg.crosshair.u * box.scale;
        const cy = box.oy + msg.crosshair.v * box.scale;
        ctx.strokeStyle = "#ff006e";
        ctx.lineWidth = 1.6 * dpr;
        ctx.beginPath();
        ctx.moveTo(cx - 10 * dpr, cy); ctx.lineTo(cx + 10 * dpr, cy);
        ctx.moveTo(cx, cy - 10 * dpr); ctx.lineTo(cx, cy + 10 * dpr);
        ctx.stroke();
    }
}

// Q1 (右上): 伪彩色实时深度图 + 霓虹垂直色标尺
function drawQ1(msg) {
    const cvs = document.getElementById("q1Canvas");
    const { w, h, dpr } = fitCanvas(cvs);
    const ctx = cvs.getContext("2d");
    const box = drawImageContain(ctx, depthImg, w, h);
    cvs._imgBox = box;

    // 右侧深度标尺条
    const barW = 10 * dpr;
    const barX = w - 24 * dpr;
    const barY = 36 * dpr;
    const barH = h - 56 * dpr;
    if (barH > 40) {
        const grad = ctx.createLinearGradient(0, barY, 0, barY + barH);
        grad.addColorStop(0.0, "#ff006e");
        grad.addColorStop(0.25, "#ffb800");
        grad.addColorStop(0.55, "#00ff9c");
        grad.addColorStop(0.80, "#00f0ff");
        grad.addColorStop(1.0, "#1d2671");
        ctx.fillStyle = grad;
        ctx.fillRect(barX, barY, barW, barH);
        ctx.strokeStyle = "rgba(0,240,255,0.65)";
        ctx.lineWidth = 1 * dpr;
        ctx.strokeRect(barX, barY, barW, barH);
        ctx.fillStyle = "#00f0ff";
        ctx.font = `700 ${Math.round(9 * dpr)}px "Consolas", monospace`;
        ctx.textAlign = "right";
        ctx.fillText("NEAR", barX - 4 * dpr, barY + 7 * dpr);
        ctx.fillText("FAR", barX - 4 * dpr, barY + barH - 2 * dpr);
        ctx.textAlign = "left";
    }

    if (msg.crosshair) {
        const cx = box.ox + msg.crosshair.u * box.scale;
        const cy = box.oy + msg.crosshair.v * box.scale;
        ctx.strokeStyle = "#00f0ff";
        ctx.lineWidth = 1.6 * dpr;
        ctx.beginPath();
        ctx.arc(cx, cy, 7 * dpr, 0, Math.PI * 2);
        ctx.stroke();
    }
}

// Q2 (左下): 赛博全息激光准星测距 (高对比度电子蓝 + 品红刻度)
function drawQ2Crosshair(msg) {
    const cvs = document.getElementById("q2Canvas");
    const { w, h, dpr } = fitCanvas(cvs);
    const ctx = cvs.getContext("2d");
    ctx.fillStyle = "#03060d";
    ctx.fillRect(0, 0, w, h);

    // 赛博微网格背景
    ctx.strokeStyle = "rgba(0, 240, 255, 0.06)";
    ctx.lineWidth = 1;
    const step = 28 * dpr;
    for (let gx = 0; gx < w; gx += step) {
        ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, h); ctx.stroke();
    }
    for (let gy = 0; gy < h; gy += step) {
        ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();
    }

    const ch = msg.crosshair || { u: msg.width * 0.5, v: msg.height * 0.5, z_mm: 0 };
    const nx = Math.max(0.22, Math.min(0.46, (ch.u / Math.max(1, msg.width)) * 0.52 + 0.12));
    const ny = Math.max(0.30, Math.min(0.72, ch.v / Math.max(1, msg.height)));
    const cx = w * nx;
    const cy = h * ny;
    const arm = Math.min(w, h) * 0.40;

    // 电子蓝激光十字线
    ctx.strokeStyle = "rgba(0, 240, 255, 0.65)";
    ctx.lineWidth = 1.2 * dpr;
    ctx.beginPath();
    ctx.moveTo(cx - arm, cy); ctx.lineTo(cx - 12 * dpr, cy);
    ctx.moveTo(cx + 12 * dpr, cy); ctx.lineTo(cx + arm, cy);
    ctx.moveTo(cx, cy - arm * 0.8); ctx.lineTo(cx, cy - 12 * dpr);
    ctx.moveTo(cx, cy + 12 * dpr); ctx.lineTo(cx, cy + arm * 0.8);
    ctx.stroke();

    // 双同心瞄准环
    ctx.strokeStyle = "#00f0ff";
    ctx.lineWidth = 1.8 * dpr;
    ctx.shadowColor = "#00f0ff";
    ctx.shadowBlur = 10;
    ctx.beginPath();
    ctx.arc(cx, cy, 10 * dpr, 0, Math.PI * 2);
    ctx.stroke();
    ctx.strokeStyle = "#ff006e";
    ctx.shadowColor = "#ff006e";
    ctx.beginPath();
    ctx.arc(cx, cy, 22 * dpr, -0.4, 0.9);
    ctx.arc(cx, cy, 22 * dpr, Math.PI - 0.4, Math.PI + 0.9);
    ctx.stroke();
    ctx.shadowBlur = 0;

    // 核心毫米读数 + 标定平面残差信息
    const zText = (ch.z_mm && ch.z_mm > 0) ? `DIST: ${Math.round(ch.z_mm)} mm` : "DIST: --- mm";
    ctx.fillStyle = "#00f0ff";
    ctx.shadowColor = "rgba(0,240,255,0.6)";
    ctx.shadowBlur = 8;
    ctx.font = `800 ${Math.round(20 * dpr)}px "Consolas", monospace`;
    ctx.textBaseline = "top";
    ctx.fillText(zText, cx + 28 * dpr, cy - 14 * dpr);
    ctx.shadowBlur = 0;

    ctx.fillStyle = "#e2f5ff";
    ctx.font = `600 ${Math.round(11 * dpr)}px "Consolas", monospace`;
    ctx.fillText(`PIXEL  (${ch.u}, ${ch.v})`, cx + 28 * dpr, cy + 14 * dpr);
    const sigStr = (msg.plane_disp_meta && msg.plane_disp_meta.sigma_d_px !== undefined)
        ? `PLANE σd: ${msg.plane_disp_meta.sigma_d_px.toFixed(3)} px`
        : `TABLE INL: ${(msg.table_inlier_pct || 0).toFixed(1)}%`;
    ctx.fillStyle = "#ff006e";
    ctx.fillText(sigStr, cx + 28 * dpr, cy + 30 * dpr);
}

// Q3 (右下): 赛博霓虹 5 扇区扫描避障雷达 (支持 CLEAR / WARN / DANGER / UNKNOWN)
function drawQ3Radar(msg) {
    const cvs = document.getElementById("q3Canvas");
    const { w, h, dpr } = fitCanvas(cvs);
    const ctx = cvs.getContext("2d");
    ctx.fillStyle = "#03060d";
    ctx.fillRect(0, 0, w, h);

    const cx = w * 0.5;
    const cy = h * 0.85;
    const rMax = Math.min(w * 0.42, h * 0.72);
    const rings = 5;

    const radar = msg.radar || { sector_alert: [0, 0, 0, 0, 0], sector_z_mm: [2200, 2200, 2200, 2200, 2200], global_alert: 0 };
    const startRad = Math.PI + (20 * Math.PI / 180);
    const stepRad = (140 / 5) * Math.PI / 180;

    for (let s = 0; s < 5; s++) {
        const a0 = startRad + s * stepRad;
        const a1 = a0 + stepRad;
        const zMm = (radar.sector_z_mm && radar.sector_z_mm[s]) ? radar.sector_z_mm[s] : 2200;
        const al = (radar.sector_alert && radar.sector_alert[s] !== undefined) ? radar.sector_alert[s] : 0;

        const bands = [
            { r0: 0,           r1: rMax * 0.25, col: al >= 2 ? "rgba(255,0,110,0.68)" : "rgba(255,0,110,0.22)" },
            { r0: rMax * 0.25, r1: rMax * 0.45, col: al >= 1 ? "rgba(255,184,0,0.58)" : "rgba(255,184,0,0.18)" },
            { r0: rMax * 0.45, r1: rMax * 0.65, col: "rgba(0,255,156,0.24)" },
        ];
        bands.forEach((b) => {
            ctx.beginPath();
            ctx.arc(cx, cy, b.r1, a0 + 0.015, a1 - 0.015);
            ctx.arc(cx, cy, b.r0, a1 - 0.015, a0 + 0.015, true);
            ctx.closePath();
            ctx.fillStyle = b.col;
            ctx.fill();
        });

        const normDist = Math.max(0.24, Math.min(0.96, zMm / 2500.0));
        ctx.beginPath();
        ctx.arc(cx, cy, rMax * Math.min(0.98, normDist + 0.07), a0 + 0.02, a1 - 0.02);
        ctx.arc(cx, cy, rMax * Math.max(0.20, normDist - 0.04), a1 - 0.02, a0 + 0.02, true);
        ctx.closePath();
        ctx.fillStyle = al === 2 ? "rgba(255,0,110,0.75)" : al === 1 ? "rgba(255,184,0,0.65)" : "rgba(0,240,255,0.45)";
        ctx.fill();
    }

    // 霓虹雷达网格
    ctx.strokeStyle = "rgba(0, 240, 255, 0.35)";
    ctx.lineWidth = 1.0 * dpr;
    for (let i = 1; i <= rings; i++) {
        ctx.beginPath();
        ctx.arc(cx, cy, (rMax * i) / rings, Math.PI, 0);
        ctx.stroke();
    }
    ctx.beginPath();
    ctx.moveTo(cx - rMax, cy); ctx.lineTo(cx + rMax, cy);
    ctx.stroke();

    // 雷达动态扫描光束
    const swGrad = ctx.createLinearGradient(cx, cy, cx + rMax * Math.cos(radarSweepAngle), cy + rMax * Math.sin(radarSweepAngle));
    swGrad.addColorStop(0, "rgba(0,240,255,0.05)");
    swGrad.addColorStop(1, "rgba(0,240,255,0.75)");
    ctx.strokeStyle = swGrad;
    ctx.lineWidth = 2.0 * dpr;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + rMax * Math.cos(radarSweepAngle), cy + rMax * Math.sin(radarSweepAngle));
    ctx.stroke();

    // 刻度标签
    const spokeDegs = [0, 20, 40, 60, 80, 90, 100, 120, 140, 160, 180];
    const lblMap = { 20: "20°", 40: "40°", 90: "90°", 140: "140°", 160: "160°" };
    ctx.fillStyle = "#7899b8";
    ctx.font = `700 ${Math.round(10 * dpr)}px "Consolas", monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    spokeDegs.forEach((deg) => {
        const rad = Math.PI + (deg * Math.PI / 180);
        ctx.strokeStyle = "rgba(0, 240, 255, 0.22)";
        ctx.lineWidth = 1 * dpr;
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(cx + rMax * Math.cos(rad), cy + rMax * Math.sin(rad));
        ctx.stroke();
        if (lblMap[deg]) {
            const lr = rMax + 15 * dpr;
            ctx.fillText(lblMap[deg], cx + lr * Math.cos(rad), cy + lr * Math.sin(rad));
        }
    });

    ctx.fillStyle = "#00f0ff";
    ctx.font = `700 ${Math.round(9.5 * dpr)}px "Consolas", monospace`;
    ctx.textBaseline = "top";
    for (let i = -rings; i <= rings; i++) {
        ctx.fillText(String(Math.abs(i) * 500), cx + (rMax * i) / rings, cy + 7 * dpr);
    }
}

function bindPick(canvasId) {
    const cvs = document.getElementById(canvasId);
    cvs.addEventListener("click", (e) => {
        if (!latestFrame || !cvs._imgBox) return;
        const rect = cvs.getBoundingClientRect();
        const dpr = cvs.width / Math.max(1, rect.width);
        const px = (e.clientX - rect.left) * dpr;
        const py = (e.clientY - rect.top) * dpr;
        const b = cvs._imgBox;
        const u = Math.round((px - b.ox) / b.scale);
        const v = Math.round((py - b.oy) / b.scale);
        if (u >= 0 && u < latestFrame.width && v >= 0 && v < latestFrame.height) {
            if (ws && ws.readyState === WebSocket.OPEN) {
                ws.send(JSON.stringify({ action: "set_crosshair", u, v }));
            }
        }
    });
}

// 雷达平滑扫描动画
function animateRadar() {
    radarSweepAngle += 0.025;
    if (radarSweepAngle > Math.PI * 2) radarSweepAngle = Math.PI;
    if (latestFrame) drawQ3Radar(latestFrame);
    requestAnimationFrame(animateRadar);
}

window.addEventListener("DOMContentLoaded", () => {
    bindPick("q0Canvas");
    bindPick("q1Canvas");
    connectWS();
    requestAnimationFrame(animateRadar);
    window.addEventListener("resize", () => {
        if (latestFrame) onFrame(latestFrame);
    });
});

/**
 * webgl_cloud.js — Open3D 风格工业级 WebGL2 真彩 3D 点云建模与青色包围盒渲染引擎
 * 零外部 CDN 依赖，默认真彩 RGB 点云 + 工程底面网格 + 青色 3D 包围盒 + 简洁 W/L/H 标注
 */

class Open3DWebGLViewport {
    constructor(canvas, overlayContainer) {
        this.canvas = canvas;
        this.overlay = overlayContainer;
        this.gl = canvas.getContext("webgl2", { antialias: true, alpha: false, preserveDrawingBuffer: true });
        if (!this.gl) {
            throw new Error("浏览器不支持 WebGL2，请使用新版 Edge / Chrome");
        }
        const gl = this.gl;

        // 稳定工业等轴视角 (默认静止方便精确观察与交互拖拽)
        this.target = [0, 20, 1200];
        this.distance = 520;
        this.yaw = -0.62;
        this.pitch = 0.46;
        this.targetYaw = this.yaw;
        this.targetPitch = this.pitch;
        this.targetDist = this.distance;
        this.autoSpin = false;

        // 场景对象树开关
        this.showCloud = true;
        this.showBBox = true;
        this.showGrid = true;
        this.colorMode = 0; // 默认 0: 真彩 RGB (与 Open3D 效果图完全一致!), 1: Turbo 深度, 2: 离桌高度
        this.pointSize = 3.2;
        this.hSliceRatio = 1.0;

        this.pointCount = 0;
        this.gridVerts = [];
        this.bboxVerts = [];
        this.obbCorners = null;
        this.measInfo = null;
        this.meta = null;
        this._userZoomed = false;
        this._cameraLockedSource = null;

        this._initShaders(gl);
        this._initBuffers(gl);
        this._initInteraction();
        this._resize();
        window.addEventListener("resize", () => this._resize());
    }

    _compile(gl, type, src) {
        const s = gl.createShader(type);
        gl.shaderSource(s, src);
        gl.compileShader(s);
        if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
            throw new Error(gl.getShaderInfoLog(s));
        }
        return s;
    }

    _link(gl, vsSrc, fsSrc) {
        const p = gl.createProgram();
        gl.attachShader(p, this._compile(gl, gl.VERTEX_SHADER, vsSrc));
        gl.attachShader(p, this._compile(gl, gl.FRAGMENT_SHADER, fsSrc));
        gl.linkProgram(p);
        if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
            throw new Error(gl.getProgramInfoLog(p));
        }
        return p;
    }

    _initShaders(gl) {
        const ptVS = `#version 300 es
        precision highp float;
        layout(location = 0) in vec3 aPos;
        layout(location = 1) in vec3 aRgb;
        layout(location = 2) in float aHeight;
        uniform mat4 uMvp;
        uniform float uPointSize;
        uniform int uColorMode;
        uniform float uZMin;
        uniform float uZMax;
        uniform float uHMax;
        uniform float uHSlice;
        out vec3 vColor;

        vec3 turboColormap(float x) {
            x = clamp(x, 0.0, 1.0);
            const vec4 kR4 = vec4(0.13572138, 4.61539260, -42.66032258, 132.13108234);
            const vec4 kG4 = vec4(0.09140261, 2.19418839, 4.84296658, -14.18503333);
            const vec4 kB4 = vec4(0.10667330, 12.64194608, -60.58204836, 110.36276771);
            const vec2 kR2 = vec2(-152.94239396, 59.28637943);
            const vec2 kG2 = vec2(4.27729857, 2.82956604);
            const vec2 kB2 = vec2(-89.90310912, 27.34824973);
            vec4 v4 = vec4(1.0, x, x * x, x * x * x);
            vec2 v2 = v4.zw * v4.z;
            return clamp(vec3(
                dot(v4, kR4) + dot(v2, kR2),
                dot(v4, kG4) + dot(v2, kG2),
                dot(v4, kB4) + dot(v2, kB2)
            ), 0.0, 1.0);
        }

        void main() {
            if (uHSlice < 0.99 && aHeight > uHMax * uHSlice) {
                gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
                gl_PointSize = 0.0;
                vColor = vec3(0.0);
                return;
            }
            gl_Position = uMvp * vec4(aPos, 1.0);
            gl_PointSize = clamp(uPointSize * (900.0 / max(gl_Position.w, 150.0)), 1.4, 7.5);
            if (uColorMode == 0) {
                vColor = aRgb;
            } else if (uColorMode == 1) {
                float zn = 1.0 - clamp((aPos.z - uZMin) / max(uZMax - uZMin, 1.0), 0.0, 1.0);
                vColor = turboColormap(zn);
            } else {
                if (aHeight < 6.0) {
                    vColor = vec3(0.28, 0.31, 0.36);
                } else {
                    float hn = clamp(aHeight / max(uHMax, 25.0), 0.0, 1.0);
                    vColor = turboColormap(0.25 + 0.72 * hn);
                }
            }
        }`;

        const ptFS = `#version 300 es
        precision highp float;
        in vec3 vColor;
        out vec4 outColor;
        void main() {
            vec2 p = gl_PointCoord - vec2(0.5);
            if (dot(p, p) > 0.25) discard;
            outColor = vec4(vColor, 1.0);
        }`;

        const lineVS = `#version 300 es
        precision highp float;
        layout(location = 0) in vec3 aPos;
        layout(location = 1) in vec4 aCol;
        uniform mat4 uMvp;
        out vec4 vCol;
        void main() {
            gl_Position = uMvp * vec4(aPos, 1.0);
            vCol = aCol;
        }`;

        const lineFS = `#version 300 es
        precision highp float;
        in vec4 vCol;
        out vec4 outColor;
        void main() {
            outColor = vCol;
        }`;

        this.ptProg = this._link(gl, ptVS, ptFS);
        this.lineProg = this._link(gl, lineVS, lineFS);

        this.uPtMvp = gl.getUniformLocation(this.ptProg, "uMvp");
        this.uPtSize = gl.getUniformLocation(this.ptProg, "uPointSize");
        this.uColorMode = gl.getUniformLocation(this.ptProg, "uColorMode");
        this.uZMin = gl.getUniformLocation(this.ptProg, "uZMin");
        this.uZMax = gl.getUniformLocation(this.ptProg, "uZMax");
        this.uHMax = gl.getUniformLocation(this.ptProg, "uHMax");
        this.uHSlice = gl.getUniformLocation(this.ptProg, "uHSlice");
        this.uLineMvp = gl.getUniformLocation(this.lineProg, "uMvp");
    }

    _initBuffers(gl) {
        this.ptVao = gl.createVertexArray();
        gl.bindVertexArray(this.ptVao);
        this.ptVbo = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this.ptVbo);
        const stride = 7 * 4;
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, stride, 0);
        gl.enableVertexAttribArray(1);
        gl.vertexAttribPointer(1, 3, gl.FLOAT, false, stride, 3 * 4);
        gl.enableVertexAttribArray(2);
        gl.vertexAttribPointer(2, 1, gl.FLOAT, false, stride, 6 * 4);
        gl.bindVertexArray(null);

        this.lineVao = gl.createVertexArray();
        gl.bindVertexArray(this.lineVao);
        this.lineVbo = gl.createBuffer();
        gl.bindBuffer(gl.ARRAY_BUFFER, this.lineVbo);
        const lStride = 7 * 4;
        gl.enableVertexAttribArray(0);
        gl.vertexAttribPointer(0, 3, gl.FLOAT, false, lStride, 0);
        gl.enableVertexAttribArray(1);
        gl.vertexAttribPointer(1, 4, gl.FLOAT, false, lStride, 3 * 4);
        gl.bindVertexArray(null);
    }

    _initInteraction() {
        let dragging = false;
        let panMode = false;
        let lastX = 0, lastY = 0;

        this.canvas.addEventListener("mousedown", (e) => {
            dragging = true;
            panMode = (e.button === 2 || e.shiftKey);
            lastX = e.clientX; lastY = e.clientY;
            this.autoSpin = false;
        });
        window.addEventListener("mouseup", () => { dragging = false; });
        window.addEventListener("mousemove", (e) => {
            if (!dragging) return;
            const dx = e.clientX - lastX;
            const dy = e.clientY - lastY;
            lastX = e.clientX; lastY = e.clientY;
            if (panMode) {
                const s = this.distance * 0.0014;
                this.target[0] -= dx * s * Math.cos(this.yaw);
                this.target[1] -= dy * s;
            } else {
                this.targetYaw -= dx * 0.0065;
                this.targetPitch = Math.max(-1.35, Math.min(1.42, this.targetPitch + dy * 0.0065));
            }
        });
        this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());
        this.canvas.addEventListener("wheel", (e) => {
            e.preventDefault();
            this._userZoomed = true;
            const factor = e.deltaY > 0 ? 1.1 : 0.91;
            this.targetDist = Math.max(120, Math.min(5000, this.targetDist * factor));
        }, { passive: false });
    }

    _resize() {
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        const rect = this.canvas.getBoundingClientRect();
        const w = Math.max(100, Math.floor(rect.width * dpr));
        const h = Math.max(100, Math.floor(rect.height * dpr));
        if (this.canvas.width !== w || this.canvas.height !== h) {
            this.canvas.width = w;
            this.canvas.height = h;
        }
    }

    setPreset(name) {
        if (name === "spin") {
            this.autoSpin = !this.autoSpin;
            return this.autoSpin;
        }
        this.autoSpin = false;
        if (name === "iso")   { this.targetYaw = -0.62; this.targetPitch = 0.46; }
        if (name === "top")   { this.targetYaw = 0.0;   this.targetPitch = 1.40; }
        if (name === "front") { this.targetYaw = 0.0;   this.targetPitch = 0.14; }
        if (name === "side")  { this.targetYaw = 1.55;  this.targetPitch = 0.25; }
        if (name === "reset") {
            this._userZoomed = false;
            this._cameraLockedSource = null;
            this.targetYaw = -0.62; this.targetPitch = 0.46;
            if (this.meta && this.meta.scene_center_mm) {
                const focus = (this.meta.meas && this.meta.meas.centroid_mm) ? this.meta.meas.centroid_mm : this.meta.scene_center_mm;
                this.target = [focus[0], focus[1], focus[2]];
            }
            if (this.meta && this.meta.scene_span_mm) {
                this.targetDist = Math.max(320, Math.min(820, this.meta.scene_span_mm * 0.92));
            }
        }
        return false;
    }

    updateScene(flatPointsF32, meta) {
        const gl = this.gl;
        if (flatPointsF32 && flatPointsF32.length >= 7) {
            this.pointCount = Math.floor(flatPointsF32.length / 7);
            gl.bindBuffer(gl.ARRAY_BUFFER, this.ptVbo);
            gl.bufferData(gl.ARRAY_BUFFER, flatPointsF32, gl.DYNAMIC_DRAW);
        } else {
            this.pointCount = 0;
        }
        this.meta = meta || {};
        this.zMin = meta.z_min_mm || 400;
        this.zMax = meta.z_max_mm || 2800;
        this.hMax = Math.max(40, (meta.meas && meta.meas.H_mm) ? meta.meas.H_mm * 1.15 : 150);

        // 严格锁定 3D 镜头视角: 仅在首次切换数据源时自动对中一次，之后连续帧绝不私自晃动或切换视角!
        const srcKey = meta.source || "default";
        if (meta.scene_center_mm && this._cameraLockedSource !== srcKey) {
            this._cameraLockedSource = srcKey;
            const focus = (meta.meas && meta.meas.centroid_mm) ? meta.meas.centroid_mm : meta.scene_center_mm;
            this.target = [focus[0], focus[1], focus[2]];
            if (meta.scene_span_mm && !this._userZoomed) {
                this.targetDist = Math.max(320, Math.min(820, meta.scene_span_mm * 0.88));
            }
        }
        this._rebuildOverlayGeometry(meta);
    }

    _rebuildOverlayGeometry(meta) {
        this.gridVerts = [];
        this.bboxVerts = [];
        const push = (arr, a, b, r, g, bl, al) => {
            arr.push(a[0], a[1], a[2], r, g, bl, al, b[0], b[1], b[2], r, g, bl, al);
        };

        // 1. 极简工程底面参考网格 (低饱和深灰细线，衬托真彩点云)
        if (meta.plane_n && meta.plane_d !== undefined && meta.scene_center_mm) {
            const n = this._norm(meta.plane_n);
            const ref = Math.abs(n[0]) < 0.8 ? [1, 0, 0] : [0, 1, 0];
            const ex = this._norm(this._cross(n, ref));
            const ey = this._norm(this._cross(n, ex));
            const c = meta.scene_center_mm;
            const h_c = n[0]*c[0] + n[1]*c[1] + n[2]*c[2] + meta.plane_d;
            const o = [c[0] - h_c*n[0], c[1] - h_c*n[1], c[2] - h_c*n[2]];
            const half = Math.max(240, (meta.scene_span_mm || 420) * 0.80);
            const steps = 12;
            for (let i = -steps; i <= steps; i++) {
                const t = (i / steps) * half;
                const major = (i === 0 || i % 4 === 0);
                const al = major ? 0.24 : 0.10;
                const p1 = [o[0] + t*ex[0] - half*ey[0], o[1] + t*ex[1] - half*ey[1], o[2] + t*ex[2] - half*ey[2]];
                const p2 = [o[0] + t*ex[0] + half*ey[0], o[1] + t*ex[1] + half*ey[1], o[2] + t*ex[2] + half*ey[2]];
                const q1 = [o[0] - half*ex[0] + t*ey[0], o[1] - half*ex[1] + t*ey[1], o[2] - half*ex[2] + t*ey[2]];
                const q2 = [o[0] + half*ex[0] + t*ey[0], o[1] + half*ex[1] + t*ey[1], o[2] + half*ex[2] + t*ey[2]];
                push(this.gridVerts, p1, p2, 0.0, 0.94, 1.0, major ? 0.34 : 0.12);
                push(this.gridVerts, q1, q2, 0.0, 0.94, 1.0, major ? 0.34 : 0.12);
            }
        }

        // 2. 赛博霓虹多目标 (TOP-4) 3D 定向包围盒 (主目标电子蓝 #00F0FF, 次目标品红/琥珀/赛博绿)
        this.obbCorners = null;
        this.measInfo = meta.meas || null;
        const edges = [
            [0,1],[2,3],[0,2],[1,3],
            [4,5],[6,7],[4,6],[5,7],
            [0,4],[1,5],[2,6],[3,7],
        ];
        const palette = [
            [0.0, 0.94, 1.0, 0.98],
            [1.0, 0.0, 0.43, 0.92],
            [1.0, 0.72, 0.0, 0.90],
            [0.0, 1.0, 0.61, 0.90],
        ];
        const objs = (meta.multi_objects && meta.multi_objects.length > 0)
            ? meta.multi_objects
            : (meta.meas ? [meta.meas] : []);
        objs.slice(0, 4).forEach((obj, idx) => {
            if (obj && obj.obb_corners_mm && obj.obb_corners_mm.length === 8) {
                const C = obj.obb_corners_mm;
                if (idx === 0) this.obbCorners = C;
                const col = palette[idx % palette.length];
                for (const [i, j] of edges) {
                    push(this.bboxVerts, C[i], C[j], col[0], col[1], col[2], col[3]);
                }
            }
        });

        // 3. 3D 空间物体运动轨迹尾迹 (trail_3d_mm -> 霓虹琥珀/品红折线 + 当前质心十字标记)
        if (meta.motion && meta.motion.trail_3d_mm && meta.motion.trail_3d_mm.length >= 2) {
            const tr = meta.motion.trail_3d_mm;
            for (let i = 1; i < tr.length; i++) {
                const alpha = 0.35 + 0.65 * (i / tr.length);
                push(this.bboxVerts, tr[i - 1], tr[i], 1.0, 0.15, 0.55, alpha);
            }
            const cur = tr[tr.length - 1];
            const arm = 28.0;
            push(this.bboxVerts, [cur[0]-arm, cur[1], cur[2]], [cur[0]+arm, cur[1], cur[2]], 1.0, 0.72, 0.0, 1.0);
            push(this.bboxVerts, [cur[0], cur[1]-arm, cur[2]], [cur[0], cur[1]+arm, cur[2]], 1.0, 0.72, 0.0, 1.0);
            push(this.bboxVerts, [cur[0], cur[1], cur[2]-arm], [cur[0], cur[1], cur[2]+arm], 1.0, 0.72, 0.0, 1.0);
        }
        this.uploadLines();
    }

    uploadLines() {
        const merged = [];
        if (this.showGrid) merged.push(...this.gridVerts);
        if (this.showBBox) merged.push(...this.bboxVerts);
        this.lineData = new Float32Array(merged);
        this.lineVertCount = Math.floor(merged.length / 7);
        const gl = this.gl;
        gl.bindBuffer(gl.ARRAY_BUFFER, this.lineVbo);
        gl.bufferData(gl.ARRAY_BUFFER, this.lineData, gl.DYNAMIC_DRAW);
    }

    _cross(a, b) { return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]; }
    _norm(a) { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0]/l, a[1]/l, a[2]/l]; }

    _mat4Perspective(fovy, aspect, near, far) {
        const f = 1.0 / Math.tan(fovy / 2);
        const nf = 1 / (near - far);
        return new Float32Array([
            f/aspect, 0, 0, 0,
            0, f, 0, 0,
            0, 0, (far+near)*nf, -1,
            0, 0, 2*far*near*nf, 0
        ]);
    }

    _mat4LookAt(eye, center, up) {
        const z = this._norm([eye[0]-center[0], eye[1]-center[1], eye[2]-center[2]]);
        const x = this._norm(this._cross(up, z));
        const y = this._cross(z, x);
        return new Float32Array([
            x[0], y[0], z[0], 0,
            x[1], y[1], z[1], 0,
            x[2], y[2], z[2], 0,
            -(x[0]*eye[0]+x[1]*eye[1]+x[2]*eye[2]),
            -(y[0]*eye[0]+y[1]*eye[1]+y[2]*eye[2]),
            -(z[0]*eye[0]+z[1]*eye[1]+z[2]*eye[2]),
            1
        ]);
    }

    _mat4Mul(a, b) {
        const out = new Float32Array(16);
        for (let c = 0; c < 4; c++) {
            for (let r = 0; r < 4; r++) {
                out[c*4+r] = a[0*4+r]*b[c*4+0] + a[1*4+r]*b[c*4+1] + a[2*4+r]*b[c*4+2] + a[3*4+r]*b[c*4+3];
            }
        }
        return out;
    }

    _project(p, mvp, w, h) {
        const x = mvp[0]*p[0] + mvp[4]*p[1] + mvp[8]*p[2] + mvp[12];
        const y = mvp[1]*p[0] + mvp[5]*p[1] + mvp[9]*p[2] + mvp[13];
        const cw = mvp[3]*p[0] + mvp[7]*p[1] + mvp[11]*p[2] + mvp[15];
        if (cw <= 1e-3) return null;
        return { x: (x/cw * 0.5 + 0.5) * w, y: (0.5 - y/cw * 0.5) * h };
    }

    render() {
        const gl = this.gl;
        this._resize();
        if (this.autoSpin) this.targetYaw += 0.005;
        this.yaw += (this.targetYaw - this.yaw) * 0.14;
        this.pitch += (this.targetPitch - this.pitch) * 0.14;
        this.distance += (this.targetDist - this.distance) * 0.14;

        const w = this.canvas.width, h = this.canvas.height;
        gl.viewport(0, 0, w, h);
        // 赛博深空黑底 (#04070e)
        gl.clearColor(0.016, 0.027, 0.055, 1.0);
        gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
        gl.enable(gl.DEPTH_TEST);
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

        const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
        const eye = [
            this.target[0] + this.distance * cp * Math.sin(this.yaw),
            this.target[1] - this.distance * sp,
            this.target[2] - this.distance * cp * Math.cos(this.yaw),
        ];
        const proj = this._mat4Perspective(Math.PI / 4.0, w / h, 20.0, 14000.0);
        const view = this._mat4LookAt(eye, this.target, [0, -1, 0]);
        const mvp = this._mat4Mul(proj, view);

        if (this.lineVertCount > 0) {
            gl.useProgram(this.lineProg);
            gl.uniformMatrix4fv(this.uLineMvp, false, mvp);
            gl.bindVertexArray(this.lineVao);
            gl.drawArrays(gl.LINES, 0, this.lineVertCount);
        }

        if (this.showCloud && this.pointCount > 0) {
            gl.useProgram(this.ptProg);
            gl.uniformMatrix4fv(this.uPtMvp, false, mvp);
            gl.uniform1f(this.uPtSize, this.pointSize);
            gl.uniform1i(this.uColorMode, this.colorMode);
            gl.uniform1f(this.uZMin, this.zMin || 400);
            gl.uniform1f(this.uZMax, this.zMax || 2800);
            gl.uniform1f(this.uHMax, this.hMax || 150);
            gl.uniform1f(this.uHSlice, this.hSliceRatio);
            gl.bindVertexArray(this.ptVao);
            gl.drawArrays(gl.POINTS, 0, this.pointCount);
        }
        gl.bindVertexArray(null);

        this._updateDimensionLabels(mvp);
    }

    _updateDimensionLabels(mvp) {
        if (!this.overlay) return;
        if (!this.showBBox || !this.obbCorners || !this.measInfo) {
            this.overlay.innerHTML = "";
            return;
        }
        const rect = this.canvas.getBoundingClientRect();
        const C = this.obbCorners;
        const m = this.measInfo;
        const mid = (a, b) => [(a[0]+b[0])*0.5, (a[1]+b[1])*0.5, (a[2]+b[2])*0.5];
        const center2d = this._project(m.centroid_mm || mid(C[0], C[7]), mvp, rect.width, rect.height);

        // 精简工业边标注 (与效果图 W: 184mm / L: 215mm / H: 122mm 完全同款)
        const tags = [
            { p: mid(C[0], C[2]), text: `W: ${Math.round(m.W_mm)}mm`, push: 42 },
            { p: mid(C[0], C[1]), text: `L: ${Math.round(m.L_mm)}mm`, push: 42 },
            { p: mid(C[1], C[5]), text: `H: ${Math.round(m.H_mm)}mm`, push: 46 },
        ];
        if (this.overlay.children.length !== tags.length) {
            this.overlay.innerHTML = tags.map(() => `<div class="dim-tag"></div>`).join("");
        }
        for (let i = 0; i < tags.length; i++) {
            const el = this.overlay.children[i];
            const sp = this._project(tags[i].p, mvp, rect.width, rect.height);
            if (!sp || sp.x < 10 || sp.x > rect.width - 10 || sp.y < 10 || sp.y > rect.height - 10) {
                el.style.opacity = "0";
            } else {
                let ox = sp.x, oy = sp.y;
                if (center2d) {
                    const vx = sp.x - center2d.x, vy = sp.y - center2d.y;
                    const vl = Math.hypot(vx, vy) || 1;
                    ox += (vx / vl) * tags[i].push;
                    oy += (vy / vl) * tags[i].push;
                }
                ox = Math.max(46, Math.min(rect.width - 46, ox));
                oy = Math.max(24, Math.min(rect.height - 46, oy));
                el.style.opacity = "1";
                el.style.transform = `translate(${ox.toFixed(1)}px, ${oy.toFixed(1)}px) translate(-50%, -50%)`;
                el.textContent = tags[i].text;
            }
        }
    }
}
window.Open3DWebGLViewport = Open3DWebGLViewport;

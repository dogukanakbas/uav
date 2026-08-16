// Connect to WebSocket Server
const wsUrl = `ws://${window.location.hostname}:${window.location.port}/ws`;
const videoWsUrl = `ws://${window.location.hostname}:${window.location.port}/ws/video`;

const ws = new WebSocket(wsUrl);
const videoWs = new WebSocket(videoWsUrl);

// Map Initialization
// We'll initialize it at Zurich (JMAVSim default coordinates)
// In JMAVSim, the local coordinates are roughly meters from the spawn point. We roughly
// convert local x/y meters <-> lat/lon around this fixed origin for visual map display
// (not a real GPS projection). Both directions share these same constants so a map
// click round-trips back to the exact local coordinates the drone's own position uses.
const latOrigin = 47.3977;
const lonOrigin = 8.5456;
const METERS_PER_DEGREE_LAT = 111111;

function localToLatLng(x, y) {
    const lat = latOrigin + (x / METERS_PER_DEGREE_LAT);
    const lon = lonOrigin + (y / (METERS_PER_DEGREE_LAT * Math.cos(latOrigin * Math.PI / 180)));
    return [lat, lon];
}

function latLngToLocal(lat, lon) {
    const x = (lat - latOrigin) * METERS_PER_DEGREE_LAT;
    const y = (lon - lonOrigin) * (METERS_PER_DEGREE_LAT * Math.cos(latOrigin * Math.PI / 180));
    return { x, y };
}

const map = L.map('map').setView([47.3977, 8.5456], 18);
L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxZoom: 19,
    attribution: '© OpenStreetMap'
}).addTo(map);

// Fix Leaflet rendering bug in flexbox containers
setTimeout(() => {
    map.invalidateSize();
}, 500);

// Drone Marker on Map
const droneIcon = L.divIcon({
    className: 'custom-drone-icon',
    html: '<i class="fa-solid fa-location-crosshairs" style="color:#ff4757; font-size:24px; filter:drop-shadow(0 0 5px rgba(255,71,87,0.8));"></i>',
    iconSize: [24, 24],
    iconAnchor: [12, 12]
});
let droneMarker = L.marker([47.3977, 8.5456], {icon: droneIcon}).addTo(map);

// DOM Elements
const chatBox = document.getElementById('chat-box');
const chatInput = document.getElementById('chat-input');
const chatSend = document.getElementById('chat-send');
const videoFeed = document.getElementById('video-feed');

const tMode = document.getElementById('t-mode');
const tMission = document.getElementById('t-mission');
const tArmed = document.getElementById('t-armed');
const tAlt = document.getElementById('t-alt');

// Handle Video WebSocket
videoWs.onmessage = function(event) {
    // The server sends a base64 encoded jpeg string
    videoFeed.src = "data:image/jpeg;base64," + event.data;
};

// Handle Data/Chat WebSocket
ws.onmessage = function(event) {
    const msg = JSON.parse(event.data);
    
    if (msg.type === "telemetry") {
        updateTelemetry(msg.data);
    } else if (msg.type === "chat_reply") {
        addMessage(msg.text, 'ai');
        // Clears the "Görev çalışıyor..." status left by the mission builder (see
        // below) -- chat/waypoint/mission replies all share this one channel, so any
        // reply is a reasonable signal to stop showing "running".
        const stepStatusEl = document.getElementById('mission-step-status');
        if (stepStatusEl) stepStatusEl.innerText = '';
    }
};

// Latest telemetry snapshot -- used as the default altitude for map-clicked mission
// points (see addMissionPoint below) so a waypoint mission maintains the drone's
// current altitude unless a later phase adds per-point altitude selection.
let lastTelemetry = null;

function updateTelemetry(data) {
    lastTelemetry = data;

    // Update Dashboard Values
    tMode.innerText = data.mode;
    tMode.className = data.mode === "OFFBOARD" ? "highlight" : "warning";

    tArmed.innerText = data.armed ? "ARMED" : "DISARMED";
    tArmed.className = data.armed ? "danger" : "warning";

    tMission.innerText = data.mission;
    tMission.className = data.mission === "KAMIKAZE" ? "danger" : "highlight";

    tAlt.innerText = data.altitude.toFixed(2) + " m";

    const [newLat, newLon] = localToLatLng(data.x, data.y);
    droneMarker.setLatLng([newLat, newLon]);
    // Optional: map.panTo([newLat, newLon]);
}

// Chat Functions
function addMessage(text, sender) {
    const div = document.createElement('div');
    div.className = `message ${sender}`;
    if (sender === 'ai') {
        div.innerHTML = `<i class="fa-solid fa-robot"></i> ${text}`;
    } else {
        div.innerText = text;
    }
    chatBox.appendChild(div);
    chatBox.scrollTop = chatBox.scrollHeight;
}

function sendMessage() {
    const text = chatInput.value.trim();
    if (!text) return;
    
    // Add to UI
    addMessage(text, 'user');
    chatInput.value = '';
    
    // Send via WS
    ws.send(JSON.stringify({
        type: 'chat',
        text: text
    }));
}

// Event Listeners
chatSend.addEventListener('click', sendMessage);
chatInput.addEventListener('keypress', function(e) {
    if (e.key === 'Enter') {
        sendMessage();
    }
});

// --- Unified mission builder (manual, map-driven control path) ---
// Independent of the chat/LLM path above -- sends one WS message type ("mission", an
// ordered list of steps) which the server resolves via mission_schema.parse_mission_steps
// -> mission_compiler.compile_mission -> the same PlanExecutor the chat path uses. This
// is what keeps manual map control available regardless of which LLMProvider (or none)
// the chat path is using, and lets one mission mix point/hold/area steps in order --
// each step continues from wherever the drone is by the time it's reached.
//
// missionSteps holds the operator-facing step objects (kind + params + the Leaflet
// layer(s) that represent it on the map, if any). stepToWire() converts one to the wire
// shape mission_schema.py expects on send.
let missionSteps = [];
let missionPolyline = null;

// Actions a GOTO_POINT step's marker may carry -- mirrors
// mission_schema._RECOGNIZED_GOTO_ACTIONS; keep in sync with that list.
const POINT_ACTIONS = [
    { value: 'NAV_TO_POINT', label: 'Git buraya' },
    { value: 'SCAN', label: 'Tara' },
    { value: 'LAND', label: 'İn' },
    { value: 'TRACK', label: 'Takip et' },
    { value: 'KAMIKAZE', label: 'Kamikaze' },
];

function actionLabel(action) {
    const found = POINT_ACTIONS.find(a => a.value === action);
    return found ? found.label : action;
}

function patternLabel(pattern) {
    return pattern === 'COVERAGE' ? 'Tüm alanı tara' : 'Sadece köşeleri tara';
}

function stepIcon(number) {
    return L.divIcon({
        className: 'mission-point-marker',
        html: String(number),
        iconSize: [22, 22],
        iconAnchor: [11, 11]
    });
}

function centroidOf(vertices) {
    const sum = vertices.reduce((acc, v) => ({ x: acc.x + v.x, y: acc.y + v.y }), { x: 0, y: 0 });
    return { x: sum.x / vertices.length, y: sum.y / vertices.length };
}

function readTargetClass(selectEl, customEl) {
    return selectEl.value === '__custom__' ? customEl.value.trim() : selectEl.value;
}

// DOM refs -------------------------------------------------------------
const gotoToggleBtn = document.getElementById('step-goto-toggle');
const areaToggleBtn = document.getElementById('step-area-toggle');
const holdToggleBtn = document.getElementById('step-hold-toggle');

const areaFormBar = document.getElementById('area-form-bar');
const areaFormCount = document.getElementById('area-form-count');
const areaFormPattern = document.getElementById('area-form-pattern');
const areaFormSpacingWrap = document.getElementById('area-form-spacing-wrap');
const areaFormSpacing = document.getElementById('area-form-spacing');
const areaFormTargetClass = document.getElementById('area-form-target-class');
const areaFormTargetClassCustom = document.getElementById('area-form-target-class-custom');
const areaFormOnDetect = document.getElementById('area-form-on-detect');
const areaFormComplete = document.getElementById('area-form-complete');
const areaFormCancel = document.getElementById('area-form-cancel');

const holdFormBar = document.getElementById('hold-form-bar');
const holdFormDuration = document.getElementById('hold-form-duration');
const holdFormTargetClass = document.getElementById('hold-form-target-class');
const holdFormTargetClassCustom = document.getElementById('hold-form-target-class-custom');
const holdFormAdd = document.getElementById('hold-form-add');
const holdFormCancel = document.getElementById('hold-form-cancel');

const stepListEl = document.getElementById('mission-step-list');
const stepStatusEl = document.getElementById('mission-step-status');
const missionSendBtn = document.getElementById('mission-send');
const missionClearBtn = document.getElementById('mission-clear');

// --- Mode state ---------------------------------------------------------
let gotoModeActive = false;
let areaModeActive = false;
let areaDraftVertices = []; // {x, y, marker} -- only while drawing a *new* area
let areaDraftPolygon = null;
let editingAreaIndex = null; // non-null while area-form-bar is editing an existing step
let editingHoldIndex = null; // non-null while hold-form-bar is editing an existing step

function setGotoMode(active) {
    gotoModeActive = active;
    gotoToggleBtn.classList.toggle('active', active);
    if (active) {
        if (areaModeActive) setAreaMode(false);
        cancelHoldForm();
    }
}

function clearAreaDraft() {
    areaDraftVertices.forEach(v => map.removeLayer(v.marker));
    areaDraftVertices = [];
    if (areaDraftPolygon) {
        map.removeLayer(areaDraftPolygon);
        areaDraftPolygon = null;
    }
}

function setAreaMode(active) {
    areaModeActive = active;
    areaToggleBtn.classList.toggle('active', active);
    areaFormBar.hidden = !active;
    clearAreaDraft();
    if (active) {
        if (gotoModeActive) setGotoMode(false);
        cancelHoldForm();
        editingAreaIndex = null;
        areaFormComplete.innerText = 'Alanı Tamamla';
        areaFormPattern.value = 'PERIMETER';
        areaFormSpacingWrap.hidden = true;
        areaFormTargetClass.value = '';
        areaFormTargetClassCustom.hidden = true;
        areaFormTargetClassCustom.value = '';
        areaFormOnDetect.value = 'KAMIKAZE';
        areaFormCount.innerText = '0 köşe seçildi';
        areaFormComplete.disabled = true;
    }
}

function cancelHoldForm() {
    holdFormBar.hidden = true;
    editingHoldIndex = null;
    holdFormAdd.innerText = 'Ekle';
}

function openHoldFormForNew() {
    setGotoMode(false);
    setAreaMode(false);
    editingHoldIndex = null;
    holdFormDuration.value = 60;
    holdFormTargetClass.value = '';
    holdFormTargetClassCustom.hidden = true;
    holdFormTargetClassCustom.value = '';
    holdFormAdd.innerText = 'Ekle';
    holdFormBar.hidden = false;
}

function openHoldFormForEdit(index) {
    setGotoMode(false);
    setAreaMode(false);
    const step = missionSteps[index];
    editingHoldIndex = index;
    holdFormDuration.value = step.duration_s;
    if (!step.target_class) {
        holdFormTargetClass.value = '';
        holdFormTargetClassCustom.hidden = true;
    } else if (step.target_class === 'person' || step.target_class === 'drone') {
        holdFormTargetClass.value = step.target_class;
        holdFormTargetClassCustom.hidden = true;
    } else {
        holdFormTargetClass.value = '__custom__';
        holdFormTargetClassCustom.hidden = false;
        holdFormTargetClassCustom.value = step.target_class;
    }
    holdFormAdd.innerText = 'Güncelle';
    holdFormBar.hidden = false;
}

function openAreaFormForEdit(index) {
    setGotoMode(false);
    if (areaModeActive) setAreaMode(false);
    cancelHoldForm();
    const step = missionSteps[index];
    editingAreaIndex = index;
    areaFormBar.hidden = false;
    areaFormCount.innerText = `${step.vertices.length} köşe (düzenleniyor)`;
    areaFormPattern.value = step.pattern;
    areaFormSpacingWrap.hidden = step.pattern !== 'COVERAGE';
    areaFormSpacing.value = step.spacing_m || 5;
    if (!step.target_class) {
        areaFormTargetClass.value = '';
        areaFormTargetClassCustom.hidden = true;
    } else if (step.target_class === 'person' || step.target_class === 'drone') {
        areaFormTargetClass.value = step.target_class;
        areaFormTargetClassCustom.hidden = true;
    } else {
        areaFormTargetClass.value = '__custom__';
        areaFormTargetClassCustom.hidden = false;
        areaFormTargetClassCustom.value = step.target_class;
    }
    areaFormOnDetect.value = step.on_detect;
    areaFormComplete.disabled = false;
    areaFormComplete.innerText = 'Güncelle';
}

// --- Adding a GOTO_POINT step -------------------------------------------
function bindGotoPopup(step) {
    const optionsHtml = POINT_ACTIONS.map(a => `<option value="${a.value}">${a.label}</option>`).join('');
    step.marker.bindPopup(`<select class="point-action-select">${optionsHtml}</select>`);
    step.marker.on('popupopen', function(e) {
        const select = e.popup.getElement().querySelector('.point-action-select');
        if (!select) return;
        select.value = step.action;
        select.onchange = function() {
            step.action = select.value;
            renderStepList();
        };
    });
}

// Builds a live GOTO_POINT step (marker + popup) but does not push/render it -- shared
// by addGotoPointStep (a fresh map click) and loadMissionFromWire (reconstructing a
// previously-sent mission, see the mission-log-entry click handler below).
function createGotoPointStep(x, y, z, action) {
    const marker = L.marker(localToLatLng(x, y), { icon: stepIcon(missionSteps.length + 1) }).addTo(map);
    const step = { kind: 'GOTO_POINT', x: x, y: y, z: z, action: action, marker: marker };
    bindGotoPopup(step);
    return step;
}

function addGotoPointStep(latlng) {
    const local = latLngToLocal(latlng.lat, latlng.lng);
    // Default to the drone's last known altitude so a plain "go here" step holds level
    // flight unless the operator picks another action.
    const altitude = lastTelemetry ? lastTelemetry.altitude : 5.0;
    missionSteps.push(createGotoPointStep(local.x, local.y, altitude, 'NAV_TO_POINT'));
    renderAll();
}

// --- Adding/updating a SCAN_AREA step ------------------------------------
// Builds a live SCAN_AREA step (polygon + numbered centroid marker) from already-known
// vertices/params but does not push/render it -- shared by areaFormComplete's "new
// area" branch and loadMissionFromWire (see the mission-log-entry click handler below).
function createScanAreaStep(vertices, altitude_m, pattern, spacing_m, target_class, on_detect) {
    const latlngs = vertices.map(v => localToLatLng(v.x, v.y));
    const polygon = L.polygon(latlngs, { color: '#ffa502', weight: 2, fillOpacity: 0.1 }).addTo(map);
    const centroid = centroidOf(vertices);
    const centroidMarker = L.marker(localToLatLng(centroid.x, centroid.y), {
        icon: stepIcon(missionSteps.length + 1),
    }).addTo(map);
    return {
        kind: 'SCAN_AREA', vertices: vertices, altitude_m: altitude_m, pattern: pattern,
        spacing_m: spacing_m, target_class: target_class, on_detect: on_detect,
        polygon: polygon, centroidMarker: centroidMarker,
    };
}

function addAreaDraftVertex(latlng) {
    const local = latLngToLocal(latlng.lat, latlng.lng);
    const marker = L.marker(latlng, { icon: stepIcon(areaDraftVertices.length + 1) }).addTo(map);
    areaDraftVertices.push({ x: local.x, y: local.y, marker: marker });

    const latlngs = areaDraftVertices.map(v => v.marker.getLatLng());
    if (areaDraftPolygon) {
        areaDraftPolygon.setLatLngs(latlngs);
    } else {
        areaDraftPolygon = L.polygon(latlngs, { color: '#ffa502', weight: 2, fillOpacity: 0.1 }).addTo(map);
    }
    areaFormCount.innerText = `${areaDraftVertices.length} köşe seçildi`;
    areaFormComplete.disabled = areaDraftVertices.length < 3;
}

// --- Removing/reordering steps -------------------------------------------
function removeStepLayers(step) {
    if (step.marker) map.removeLayer(step.marker);
    if (step.polygon) map.removeLayer(step.polygon);
    if (step.centroidMarker) map.removeLayer(step.centroidMarker);
}

function removeStep(index) {
    removeStepLayers(missionSteps[index]);
    missionSteps.splice(index, 1);
    renderAll();
}

function moveStep(index, delta) {
    const target = index + delta;
    if (target < 0 || target >= missionSteps.length) return;
    const tmp = missionSteps[index];
    missionSteps[index] = missionSteps[target];
    missionSteps[target] = tmp;
    renderAll();
}

function editStep(index) {
    const step = missionSteps[index];
    if (step.kind === 'GOTO_POINT') step.marker.openPopup();
    else if (step.kind === 'HOLD') openHoldFormForEdit(index);
    else if (step.kind === 'SCAN_AREA') openAreaFormForEdit(index);
}

function clearAllSteps() {
    missionSteps.forEach(removeStepLayers);
    missionSteps = [];
    renderAll();
}

// --- Rendering ------------------------------------------------------------
function stepPosition(step) {
    if (step.kind === 'GOTO_POINT') return step.marker.getLatLng();
    if (step.kind === 'SCAN_AREA') return step.centroidMarker.getLatLng();
    return null; // HOLD has no map position of its own
}

function renumberMapLabels() {
    missionSteps.forEach((step, idx) => {
        if (step.kind === 'GOTO_POINT') step.marker.setIcon(stepIcon(idx + 1));
        else if (step.kind === 'SCAN_AREA') step.centroidMarker.setIcon(stepIcon(idx + 1));
    });
}

function rebuildMissionPolyline() {
    if (missionPolyline) {
        map.removeLayer(missionPolyline);
        missionPolyline = null;
    }
    const positions = missionSteps.map(stepPosition).filter(Boolean);
    if (positions.length >= 2) {
        missionPolyline = L.polyline(positions, { color: '#40e0d0', weight: 2, dashArray: '4 4' }).addTo(map);
    }
}

function summarizeStep(step) {
    if (step.kind === 'GOTO_POINT') {
        return `📍 Nokta (${step.x.toFixed(1)}, ${step.y.toFixed(1)}) — ${actionLabel(step.action)}`;
    }
    if (step.kind === 'HOLD') {
        const bits = [`${step.duration_s.toFixed(0)}sn bekle`];
        if (step.target_class) bits.push(`hedef: ${step.target_class}`);
        return `⏱️ ${bits.join(', ')}`;
    }
    if (step.kind === 'SCAN_AREA') {
        const bits = [`${step.vertices.length} köşe`, patternLabel(step.pattern)];
        if (step.target_class) bits.push(`hedef: ${step.target_class}`);
        bits.push(step.on_detect === 'FOLLOW' ? 'tespitte: takip (yakında)' : 'tespitte: kamikaze');
        return `🗺️ Alan — ${bits.join(', ')}`;
    }
    return '';
}

function renderStepList() {
    stepListEl.innerHTML = '';
    if (missionSteps.length === 0) {
        const empty = document.createElement('div');
        empty.className = 'mission-step-empty';
        empty.innerText = 'Henüz adım eklenmedi. Haritadan nokta/alan ekleyin veya bir bekleme adımı oluşturun.';
        stepListEl.appendChild(empty);
        return;
    }
    missionSteps.forEach((step, idx) => {
        const card = document.createElement('div');
        card.className = 'mission-step-card';
        card.innerHTML = `
            <span class="mission-step-index">${idx + 1}</span>
            <span class="mission-step-summary">${summarizeStep(step)}</span>
            <span class="mission-step-controls">
                <button class="step-btn" title="Yukarı taşı">▲</button>
                <button class="step-btn" title="Aşağı taşı">▼</button>
                <button class="step-btn" title="Düzenle">✎</button>
                <button class="step-btn" title="Sil">🗑</button>
            </span>
        `;
        const [upBtn, downBtn, editBtn, removeBtn] = card.querySelectorAll('.step-btn');
        upBtn.addEventListener('click', () => moveStep(idx, -1));
        downBtn.addEventListener('click', () => moveStep(idx, 1));
        editBtn.addEventListener('click', () => editStep(idx));
        removeBtn.addEventListener('click', () => removeStep(idx));
        stepListEl.appendChild(card);
    });
}

function renderAll() {
    renumberMapLabels();
    rebuildMissionPolyline();
    renderStepList();
    missionSendBtn.disabled = missionSteps.length === 0;
    missionClearBtn.disabled = missionSteps.length === 0;
}

// --- Sending ----------------------------------------------------------
function stepToWire(step) {
    if (step.kind === 'GOTO_POINT') {
        return { kind: 'GOTO_POINT', params: { x: step.x, y: step.y, z: step.z, action: step.action } };
    }
    if (step.kind === 'HOLD') {
        return { kind: 'HOLD', params: { duration_s: step.duration_s, target_class: step.target_class } };
    }
    // SCAN_AREA
    const params = {
        vertices: step.vertices,
        altitude_m: step.altitude_m,
        pattern: step.pattern,
        target_class: step.target_class,
        on_detect: step.on_detect,
    };
    if (step.pattern === 'COVERAGE') params.spacing_m = step.spacing_m;
    return { kind: 'SCAN_AREA', params: params };
}

// --- Event wiring -------------------------------------------------------
map.on('click', function(e) {
    if (gotoModeActive) addGotoPointStep(e.latlng);
    else if (areaModeActive) addAreaDraftVertex(e.latlng);
});

gotoToggleBtn.addEventListener('click', function() {
    setGotoMode(!gotoModeActive);
});

areaToggleBtn.addEventListener('click', function() {
    setAreaMode(!areaModeActive);
});

areaFormPattern.addEventListener('change', function() {
    areaFormSpacingWrap.hidden = areaFormPattern.value !== 'COVERAGE';
});

areaFormTargetClass.addEventListener('change', function() {
    areaFormTargetClassCustom.hidden = areaFormTargetClass.value !== '__custom__';
});

areaFormCancel.addEventListener('click', function() {
    if (editingAreaIndex !== null) {
        editingAreaIndex = null;
        areaFormComplete.innerText = 'Alanı Tamamla';
        areaFormBar.hidden = true;
    } else {
        setAreaMode(false);
    }
});

areaFormComplete.addEventListener('click', function() {
    if (editingAreaIndex !== null) {
        const step = missionSteps[editingAreaIndex];
        step.pattern = areaFormPattern.value;
        step.spacing_m = step.pattern === 'COVERAGE' ? parseFloat(areaFormSpacing.value) : null;
        step.target_class = readTargetClass(areaFormTargetClass, areaFormTargetClassCustom) || null;
        step.on_detect = areaFormOnDetect.value;
        editingAreaIndex = null;
        areaFormComplete.innerText = 'Alanı Tamamla';
        areaFormBar.hidden = true;
        renderAll();
        return;
    }

    if (areaDraftVertices.length < 3) return;
    const vertices = areaDraftVertices.map(v => ({ x: v.x, y: v.y }));
    const pattern = areaFormPattern.value;
    const spacing_m = pattern === 'COVERAGE' ? parseFloat(areaFormSpacing.value) : null;
    const target_class = readTargetClass(areaFormTargetClass, areaFormTargetClassCustom) || null;
    const on_detect = areaFormOnDetect.value;
    const altitude_m = lastTelemetry ? lastTelemetry.altitude : 5.0;

    // Discard the draft's numbered vertex markers + polygon; createScanAreaStep draws
    // this step's own persistent polygon + centroid marker in their place.
    clearAreaDraft();
    missionSteps.push(createScanAreaStep(vertices, altitude_m, pattern, spacing_m, target_class, on_detect));
    setAreaMode(false);
    renderAll();
});

holdToggleBtn.addEventListener('click', function() {
    if (!holdFormBar.hidden && editingHoldIndex === null) {
        cancelHoldForm();
    } else {
        openHoldFormForNew();
    }
});

holdFormTargetClass.addEventListener('change', function() {
    holdFormTargetClassCustom.hidden = holdFormTargetClass.value !== '__custom__';
});

holdFormCancel.addEventListener('click', cancelHoldForm);

holdFormAdd.addEventListener('click', function() {
    const duration_s = parseFloat(holdFormDuration.value);
    if (!duration_s || duration_s <= 0) return;
    const target_class = readTargetClass(holdFormTargetClass, holdFormTargetClassCustom) || null;

    if (editingHoldIndex !== null) {
        const step = missionSteps[editingHoldIndex];
        step.duration_s = duration_s;
        step.target_class = target_class;
    } else {
        missionSteps.push({ kind: 'HOLD', duration_s: duration_s, target_class: target_class });
    }
    cancelHoldForm();
    renderAll();
});

// --- Reloading a previously-sent mission from the chat log ---------------
// wireStep shape here is exactly stepToWire()'s output ({kind, params}) -- sufficient
// to fully reconstruct live steps (and their map layers) via
// createGotoPointStep/createScanAreaStep, the same helpers fresh map clicks use.
function loadMissionFromWire(wireSteps) {
    clearAllSteps();
    wireSteps.forEach(function(wireStep) {
        const p = wireStep.params;
        if (wireStep.kind === 'GOTO_POINT') {
            missionSteps.push(createGotoPointStep(p.x, p.y, p.z, p.action));
        } else if (wireStep.kind === 'HOLD') {
            missionSteps.push({ kind: 'HOLD', duration_s: p.duration_s, target_class: p.target_class });
        } else if (wireStep.kind === 'SCAN_AREA') {
            missionSteps.push(
                createScanAreaStep(p.vertices, p.altitude_m, p.pattern, p.spacing_m, p.target_class, p.on_detect)
            );
        }
    });
    renderAll();
}

// A sent-mission chat entry doubles as a "load this back into the builder" button --
// click it to restore those exact steps for further editing/resending.
function addMissionSentMessage(wireSteps) {
    const div = document.createElement('div');
    div.className = 'message user mission-log-entry';
    div.innerText = `${wireSteps.length} adımlı görev gönderildi. (düzenlemek için tıkla)`;
    div.title = 'Bu görevi düzenleme paneline geri yükle';
    div.addEventListener('click', function() {
        loadMissionFromWire(wireSteps);
    });
    chatBox.appendChild(div);
    chatBox.scrollTop = chatBox.scrollHeight;
}

missionSendBtn.addEventListener('click', function() {
    if (missionSteps.length === 0) return;
    const steps = missionSteps.map(stepToWire);
    ws.send(JSON.stringify({ type: 'mission', steps: steps }));
    addMissionSentMessage(steps);
    stepStatusEl.innerText = 'Görev çalışıyor…';
    clearAllSteps();
});

missionClearBtn.addEventListener('click', clearAllSteps);

renderAll();

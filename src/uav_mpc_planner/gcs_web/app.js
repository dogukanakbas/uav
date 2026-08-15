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

// --- Map Mission Assignment (manual, click-to-waypoint control path) ---
// Independent of the chat/LLM path above -- both send different WS message types
// ("waypoint_mission" here vs "chat") but the server resolves both through the same
// validated MissionPlan -> PlanExecutor pipeline (see mission_planner/manual_plan.py).
// This is what keeps manual map control available regardless of which LLMProvider (or
// none) the chat path is using.
let missionModeActive = false;
let pendingPoints = []; // {x, y, z, marker}
let missionPolyline = null;

const missionToggleBtn = document.getElementById('map-mission-toggle');
const missionBar = document.getElementById('map-mission-bar');
const missionCountLabel = document.getElementById('map-mission-count');
const missionSendBtn = document.getElementById('map-mission-send');
const missionClearBtn = document.getElementById('map-mission-clear');

function updateMissionBar() {
    missionCountLabel.innerText = `${pendingPoints.length} nokta seçildi`;
    missionSendBtn.disabled = pendingPoints.length === 0;
    missionClearBtn.disabled = pendingPoints.length === 0;
}

function clearPendingPoints() {
    pendingPoints.forEach(p => map.removeLayer(p.marker));
    pendingPoints = [];
    if (missionPolyline) {
        map.removeLayer(missionPolyline);
        missionPolyline = null;
    }
    updateMissionBar();
}

function setMissionMode(active) {
    missionModeActive = active;
    missionToggleBtn.classList.toggle('active', active);
    missionBar.hidden = !active;
    if (!active) {
        clearPendingPoints();
    }
}

function addMissionPoint(latlng) {
    const local = latLngToLocal(latlng.lat, latlng.lng);
    // Default to the drone's last known altitude so a map route holds level flight
    // unless a later phase adds per-point altitude selection.
    const altitude = lastTelemetry ? lastTelemetry.altitude : 5.0;

    const marker = L.marker(latlng, {
        icon: L.divIcon({
            className: 'mission-point-marker',
            html: String(pendingPoints.length + 1),
            iconSize: [22, 22],
            iconAnchor: [11, 11]
        })
    }).addTo(map);
    pendingPoints.push({ x: local.x, y: local.y, z: altitude, marker: marker });

    const latlngs = pendingPoints.map(p => p.marker.getLatLng());
    if (missionPolyline) {
        missionPolyline.setLatLngs(latlngs);
    } else {
        missionPolyline = L.polyline(latlngs, { color: '#40e0d0', weight: 2, dashArray: '4 4' }).addTo(map);
    }
    updateMissionBar();
}

map.on('click', function(e) {
    if (missionModeActive) {
        addMissionPoint(e.latlng);
    }
});

missionToggleBtn.addEventListener('click', function() {
    setMissionMode(!missionModeActive);
});

missionSendBtn.addEventListener('click', function() {
    if (pendingPoints.length === 0) return;
    const points = pendingPoints.map(p => ({ x: p.x, y: p.y, z: p.z }));
    ws.send(JSON.stringify({ type: 'waypoint_mission', points: points }));
    addMessage(`${points.length} noktalı rota gönderildi.`, 'user');
    clearPendingPoints();
    setMissionMode(false);
});

missionClearBtn.addEventListener('click', clearPendingPoints);

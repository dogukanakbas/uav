// Connect to WebSocket Server
const wsUrl = `ws://${window.location.hostname}:${window.location.port}/ws`;
const videoWsUrl = `ws://${window.location.hostname}:${window.location.port}/ws/video`;

const ws = new WebSocket(wsUrl);
const videoWs = new WebSocket(videoWsUrl);

// Map Initialization
// We'll initialize it at Zurich (JMAVSim default coordinates)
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

function updateTelemetry(data) {
    // Update Dashboard Values
    tMode.innerText = data.mode;
    tMode.className = data.mode === "OFFBOARD" ? "highlight" : "warning";
    
    tArmed.innerText = data.armed ? "ARMED" : "DISARMED";
    tArmed.className = data.armed ? "danger" : "warning";
    
    tMission.innerText = data.mission;
    tMission.className = data.mission === "KAMIKAZE" ? "danger" : "highlight";
    
    tAlt.innerText = data.altitude.toFixed(2) + " m";
    
    // In JMAVSim, the local coordinates are roughly meters from the spawn point.
    // We can roughly convert meters to lat/lon for visual effect on the map.
    // 1 degree lat ~ 111,111 meters.
    const latOrigin = 47.3977;
    const lonOrigin = 8.5456;
    const newLat = latOrigin + (data.x / 111111);
    const newLon = lonOrigin + (data.y / (111111 * Math.cos(latOrigin * Math.PI / 180)));
    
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

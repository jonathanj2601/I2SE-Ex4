// All assets and processing are local. Hardware capabilities come from the launcher.
const $ = id => document.getElementById(id);
let view = 'overlay';
let busy = false;
let cameraAvailable = false;
let motionEnabled = false;
let recording = false;
let historyKey = '';
// The guided session opens the page with ?race: its fixed settings, never the arming text.
const guidedRace = new URLSearchParams(location.search).has('race');

async function jsonRequest(path, options = {}) {
  const response = await fetch(path, options);
  const body = await response.json();
  if (!response.ok) throw new Error(body.detail || 'Request failed');
  return body;
}

function post(path, body) {
  return jsonRequest(path, {method: 'POST', headers: {'Content-Type': 'application/json'},
                           body: JSON.stringify(body)});
}

function modeChanged() {
  const mode = $('mode').value;
  // Physical percentages span the profile's verified byte range, not the
  // protocol's full motor range. The server still applies the profile cap.
  $('throttle').max = mode === 'physical-race' ? '1' : '0.7';
  $('throttleValue').textContent = Math.round(100 * Number($('throttle').value)) + '%';
  $('simOptions').hidden = mode !== 'simulation';
  $('sourceOptions').hidden = mode !== 'replay';
  $('throttleOptions').hidden = !['simulation','physical-race'].includes(mode);
  $('physicalNotice').hidden = ['simulation', 'replay'].includes(mode);
  $('armOptions').hidden = mode !== 'physical-race';
  const supported = ['simulation', 'replay'].includes(mode) ||
    (mode === 'camera-preview' && cameraAvailable) ||
    (mode === 'physical-race' && motionEnabled && $('armAck').value === 'ARM REAL CAR');
  $('start').disabled = !supported || busy;
  $('start').textContent = mode === 'simulation' ? 'Start simulation' :
    mode === 'replay' ? 'Analyze video' : mode === 'camera-preview' ?
    (cameraAvailable ? 'Start camera preview' : 'Authorize camera on laptop') :
    (motionEnabled ? 'Arm and start physical race' : 'Physical racing locked');
}

function refreshFrame() {
  const path = '/api/stream/' + view;
  if ($('video').getAttribute('src') !== path) $('video').src = path;
  $('video').style.display = 'block';
  $('empty').hidden = true;
}

async function stopRun() {
  try { await post('/api/stop', {}); }
  catch (error) { $('error').textContent = 'Stop request failed: ' + error.message; }
}

$('mode').onchange = () => {
  if ($('mode').value === 'physical-race') $('throttle').value = guidedRace ? '1' : '.15';
  modeChanged();
};
$('throttle').oninput = () => {
  $('throttleValue').textContent = Math.round(100 * Number($('throttle').value)) + '%';
};
$('armAck').oninput = modeChanged;
$('stop').onclick = stopRun;
$('clearFault').onclick = async () => {
  try { await post('/api/clear-fault', {confirmed: true}); }
  catch (error) { $('error').textContent = error.message; }
};
document.addEventListener('keydown', event => {
  if (event.key === 'Escape' && busy) stopRun();
});

document.querySelectorAll('[data-view]').forEach(button => {
  button.onclick = () => {
    view = button.dataset.view;
    document.querySelectorAll('[data-view]').forEach(item => item.classList.toggle('active', item === button));
    refreshFrame();
  };
});

$('start').onclick = async () => {
  busy = true;
  modeChanged();
  try {
    await post('/api/start', {
      mode: $('mode').value, layout: $('layout').value, style: $('style').value,
      source: $('source').value, duration: Number($('duration').value),
      max_throttle: Number($('throttle').value), record: $('record').checked,
      countdown: 3, arm_ack: $('armAck').value
    });
    $('armAck').value = '';
    $('error').textContent = '';
    if (window.innerWidth <= 800) $('video').parentElement.scrollIntoView({behavior: 'smooth', block: 'center'});
  } catch (error) {
    busy = false;
    $('error').textContent = error.message;
    modeChanged();
  }
};

$('toggleRecording').onclick = async () => {
  try { await post('/api/recording', {enabled: !recording}); }
  catch (error) { $('error').textContent = error.message; }
};

async function refreshHistory() {
  try {
    const sessions = await jsonRequest('/api/history');
    $('history').replaceChildren();
    for (const session of sessions) {
      const row = document.createElement('tr');
      for (const value of [session.session_id, session.written_frames, session.error || 'Finalized']) {
        const cell = document.createElement('td');
        cell.textContent = value;
        row.append(cell);
      }
      const files = document.createElement('td');
      files.className = 'session-files';
      for (const name of session.files || []) {
        const link = document.createElement('a');
        link.href = '/api/sessions/' + encodeURIComponent(session.session_id) + '/files/' + encodeURIComponent(name);
        link.textContent = name === 'telemetry.csv' ? 'CSV' : name === 'overlay.mp4' ? 'Overlay' :
          name.startsWith('original.') ? 'Original' : 'Report';
        files.append(link);
      }
      row.append(files);
      $('history').append(row);
    }
  } catch (error) { $('error').textContent = 'History unavailable: ' + error.message; }
}

async function poll() {
  try {
    const state = await jsonRequest('/api/status');
    cameraAvailable = Boolean(state.camera_available);
    motionEnabled = Boolean(state.motion_enabled);
    recording = Boolean(state.recording);
    $('clearFault').hidden = !state.fault_latched;
    $('state').textContent = (state.mode ? state.mode + ' · ' : '') + state.safety_state +
      (state.camera_waiting ? ' · waiting for camera' : '');
    $('timer').textContent = (state.elapsed_s || 0).toFixed(1) + 's';
    $('laps').textContent = state.laps || 0;
    $('confidence').textContent = state.confidence == null ? '—' : Math.round(100 * state.confidence) + '%';
    $('processing').textContent = state.processing_ms == null ? '—' : state.processing_ms.toFixed(0) + 'ms';
    $('frames').textContent = state.frames + ' frames';
    $('controls').textContent = 'Wheel ' + (state.wheel == null ? '—' : state.wheel.toFixed(0) + '%') +
      ' · Speed request ' + (state.speed == null ? '—' : state.speed.toFixed(0) + '%') +
      (state.transmitted_throttle_byte == null ? '' : ' · UDP TX byte ' + state.transmitted_throttle_byte) +
      (state.mode !== 'physical-race' || state.controller_max_throttle == null ? '' :
        ' · Controller cap ' + Math.round(100 * state.controller_max_throttle) + '%');
    $('observation').textContent = (state.observation || 'No observations') +
      (state.perception_reason ? ' · ' + state.perception_reason : '');
    $('offtrack').textContent = (state.off_track_events || 0) + ' off-track events';
    $('countdown').textContent = state.stage === 'countdown' ? state.countdown : '';
    $('error').textContent = state.error || state.timestamp_warning || '';
    busy = ['starting', 'opening', 'countdown', 'running', 'stopping', 'finalizing'].includes(state.stage);
    $('toggleRecording').disabled = !['running', 'countdown'].includes(state.stage);
    $('toggleRecording').textContent = recording ? 'Stop recording' : 'Start recording';
    modeChanged();
    const key = [state.stage, state.session_id, recording, state.recording_finalizing].join('|');
    if (key !== historyKey) { refreshHistory(); historyKey = key; }
    if (state.frames) refreshFrame();
  } catch (error) { $('state').textContent = 'Dashboard disconnected'; }
  setTimeout(poll, 500);
}

jsonRequest('/api/sources').then(sources => {
  for (const source of sources) {
    const option = document.createElement('option');
    option.value = source;
    option.textContent = source;
    $('source').append(option);
  }
}).catch(error => { $('error').textContent = error.message; });
if (guidedRace) {
  $('mode').value = 'physical-race';
  $('throttle').max = '1';
  $('throttle').value = '1';
  $('duration').value = '60';
  $('record').checked = true;
  modeChanged();
}
poll();
refreshHistory();

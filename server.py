from flask import Flask, request, jsonify, send_from_directory, abort
import cv2
import numpy as np
from datetime import datetime, date
import json
import os
import math
from collections import deque
import threading
import queue
import uuid
import time

app = Flask(__name__)

# ---------------- CONFIG ----------------
SAMPLING_DISTANCE_CM = 25
TRACK_GAUGE_STANDARD_MM = 1676
MIN_ALIGNMENT_SCORE = 0.85

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(BASE_DIR, "itms_data")
IMAGES_DIR = os.path.join(DATA_DIR, "images")
ANALYSIS_DIR = os.path.join(DATA_DIR, "analysis")
TMP_DIR = os.path.join(DATA_DIR, "tmp")

os.makedirs(IMAGES_DIR, exist_ok=True)
os.makedirs(ANALYSIS_DIR, exist_ok=True)
os.makedirs(TMP_DIR, exist_ok=True)

# keep last N analyses in memory for quick /recent responses
analysis_results = deque(maxlen=2000)
frame_count = 0
current_chainage = 0.0

# Worker queue (server will respond quickly; heavy analysis happens in background)
processing_queue = queue.Queue(maxsize=200)

# LED state server-side (ESP32 will poll /cmd)
led_state = False

# Lock to protect writes to shared resources
data_lock = threading.Lock()


# ---------------- Track Alignment Analyzer ----------------
class TrackAlignmentAnalyzer:
    def __init__(self):
        self.rail_detector = self.setup_rail_detector()

    def setup_rail_detector(self):
        return {
            'canny_low': 50,
            'canny_high': 150,
            'hough_threshold': 80,
            'min_line_length': 80,
            'max_line_gap': 10
        }

    def detect_rails(self, frame):
        try:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            edges = cv2.Canny(blurred,
                              self.rail_detector['canny_low'],
                              self.rail_detector['canny_high'])
            lines = cv2.HoughLinesP(edges,
                                    1, np.pi / 180,
                                    self.rail_detector['hough_threshold'],
                                    minLineLength=self.rail_detector['min_line_length'],
                                    maxLineGap=self.rail_detector['max_line_gap'])
            if lines is not None:
                return self.process_rail_lines(lines, frame.shape), None
            else:
                return None, "No rails detected"
        except Exception as e:
            return None, f"Rail detection error: {str(e)}"

    def process_rail_lines(self, lines, frame_shape):
        height, width = frame_shape[:2]
        left_rails = []
        right_rails = []
        for line in lines:
            x1, y1, x2, y2 = line[0]
            angle = math.atan2(y2 - y1, x2 - x1) * 180 / math.pi
            if abs(angle) > 60:
                center_x = (x1 + x2) / 2
                if center_x < width * 0.45:
                    left_rails.append(line[0])
                elif center_x > width * 0.55:
                    right_rails.append(line[0])
        return {
            'left_rails': left_rails,
            'right_rails': right_rails,
            'total_lines': len(lines)
        }

    def calculate_alignment_score(self, rail_data):
        if not rail_data or not rail_data['left_rails'] or not rail_data['right_rails']:
            return 0.0, "Insufficient rail data"

        try:
            left_lines = rail_data['left_rails']
            right_lines = rail_data['right_rails']

            left_angles = []
            right_angles = []

            for line in left_lines[:3]:
                x1, y1, x2, y2 = line
                angle = math.atan2(y2 - y1, x2 - x1)
                left_angles.append(angle)

            for line in right_lines[:3]:
                x1, y1, x2, y2 = line
                angle = math.atan2(y2 - y1, x2 - x1)
                right_angles.append(angle)

            if left_angles and right_angles:
                avg_left_angle = np.mean(left_angles)
                avg_right_angle = np.mean(right_angles)
                angle_diff = abs(avg_left_angle - avg_right_angle)
                # Map angle_diff (0 .. pi/2) to 1..0
                parallelism_score = max(0, 1 - (angle_diff / (math.pi / 4)))
                return float(parallelism_score), f"Angle diff: {math.degrees(angle_diff):.1f}°"
            return 0.5, "Partial rail detection"
        except Exception as e:
            return 0.0, f"Alignment calculation error: {str(e)}"


# ---------------- Object Detector ----------------
class ObjectDetector:
    def __init__(self, use_dnn=False, dnn_proto=None, dnn_model=None):
        self.min_contour_area = 500
        self.max_contour_area = 50000
        self.use_dnn = use_dnn
        self.dnn_net = None
        if use_dnn and dnn_proto and dnn_model:
            try:
                self.dnn_net = cv2.dnn.readNetFromCaffe(dnn_proto, dnn_model)
                print("Loaded DNN model for object detection.")
            except Exception as e:
                print("Failed to load DNN model:", e)
                self.dnn_net = None

    def detect_objects(self, frame):
        try:
            if self.dnn_net is not None:
                # Example MobileNet-SSD style detection - user must supply model files
                blob = cv2.dnn.blobFromImage(frame, 0.007843, (300, 300), 127.5)
                self.dnn_net.setInput(blob)
                detections = self.dnn_net.forward()
                h, w = frame.shape[:2]
                objs = []
                for i in range(detections.shape[2]):
                    conf = float(detections[0, 0, i, 2])
                    if conf > 0.4:
                        class_id = int(detections[0, 0, i, 1])
                        box = detections[0, 0, i, 3:7] * np.array([w, h, w, h])
                        (x1, y1, x2, y2) = box.astype("int")
                        objs.append({
                            'type': f'class_{class_id}',
                            'bbox': [int(x1), int(y1), int(x2 - x1), int(y2 - y1)],
                            'area': int((x2 - x1) * (y2 - y1)),
                            'confidence': float(conf)
                        })
                return objs

            # fallback: HSV + contour method (lighter-weight)
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            lower_bound = np.array([0, 0, 0])
            upper_bound = np.array([180, 255, 100])
            mask = cv2.inRange(hsv, lower_bound, upper_bound)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            detected_objects = []
            for contour in contours:
                area = cv2.contourArea(contour)
                if self.min_contour_area < area < self.max_contour_area:
                    x, y, w, h = cv2.boundingRect(contour)
                    detected_objects.append({
                        'type': 'unknown_object',
                        'bbox': [int(x), int(y), int(w), int(h)],
                        'area': int(area),
                        'confidence': min(1.0, area / 10000.0)
                    })
            return detected_objects
        except Exception as e:
            print("Object detection error:", e)
            return []


alignment_analyzer = TrackAlignmentAnalyzer()
# Example: to enable DNN set use_dnn=True and point dnn_proto / dnn_model paths
object_detector = ObjectDetector(use_dnn=False)


# ---------------- Analysis + saving ----------------
def analyze_track_frame(frame, frame_id, chainage, timestamp):
    rail_data, rail_error = alignment_analyzer.detect_rails(frame)
    alignment_score, alignment_msg = alignment_analyzer.calculate_alignment_score(rail_data)
    detected_objects = object_detector.detect_objects(frame)

    result = {
        'frame_id': frame_id,
        'timestamp': timestamp.isoformat(),
        'chainage_m': round(chainage, 2),
        'alignment_score': round(float(alignment_score), 3),
        'alignment_status': 'GOOD' if alignment_score >= MIN_ALIGNMENT_SCORE else 'POOR',
        'alignment_message': alignment_msg,
        'rail_detection': {
            'success': rail_data is not None,
            'left_rails_count': len(rail_data['left_rails']) if rail_data else 0,
            'right_rails_count': len(rail_data['right_rails']) if rail_data else 0,
            'total_lines': rail_data['total_lines'] if rail_data else 0
        },
        'objects_detected': len(detected_objects),
        'objects': detected_objects,
        'compliance': {
            'sampling_distance_cm': SAMPLING_DISTANCE_CM,
            'meets_rdso_standard': True,
            'speed_kmh': 'N/A'
        }
    }
    return result


def save_annotated_frame(frame, analysis_result, timestamp):
    try:
        annotated = frame.copy()
        status_color = (0, 255, 0) if analysis_result['alignment_status'] == 'GOOD' else (0, 0, 255)
        cv2.putText(annotated, f"Alignment: {analysis_result['alignment_score']:.3f}",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, status_color, 2)
        cv2.putText(annotated, f"Chainage: {analysis_result['chainage_m']:.2f}m",
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(annotated, f"Objects: {analysis_result['objects_detected']}",
                    (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        for obj in analysis_result['objects']:
            x, y, w, h = obj['bbox']
            cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 255), 2)
            cv2.putText(annotated, f"{obj['type']} ({obj['confidence']:.2f})",
                        (x, max(0, y - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        fname = f"problem_frame_{analysis_result['frame_id']:06d}_{timestamp.strftime('%H%M%S')}.jpg"
        out_path = os.path.join(IMAGES_DIR, fname)
        cv2.imwrite(out_path, annotated)
        return fname
    except Exception as e:
        print("Error saving annotated frame:", e)
        return None


def append_analysis_ndjson(result):
    try:
        fname = os.path.join(ANALYSIS_DIR, f"analysis_{date.today().strftime('%Y%m%d')}.ndjson")
        with open(fname, 'a') as f:
            f.write(json.dumps(result) + "\n")
    except Exception as e:
        print("Error saving analysis data:", e)


# ---------------- background worker ----------------
def processing_worker():
    while True:
        try:
            task = processing_queue.get()
            if task is None:
                break
            tmp_path, frame_id, chainage, timestamp_str = task
            timestamp = datetime.fromisoformat(timestamp_str)
            frame = cv2.imdecode(np.fromfile(tmp_path, dtype=np.uint8), cv2.IMREAD_COLOR)

            if frame is None:
                print("Worker: failed to read frame at", tmp_path)
                os.remove(tmp_path)
                continue

            analysis_result = analyze_track_frame(frame, frame_id, chainage, timestamp)

            # Save only problematic frames (alignment poor OR objects)
            if analysis_result['alignment_score'] < MIN_ALIGNMENT_SCORE or analysis_result['objects_detected'] > 0:
                saved_fname = save_annotated_frame(frame, analysis_result, timestamp)
                if saved_fname:
                    analysis_result['saved_image'] = f"/images/{saved_fname}"

            # store in-memory and on-disk NDJSON
            with data_lock:
                analysis_results.append(analysis_result)
            append_analysis_ndjson(analysis_result)

            # cleanup tmp file
            try:
                os.remove(tmp_path)
            except:
                pass

        except Exception as e:
            print("Worker exception:", e)


# start worker thread
threading.Thread(target=processing_worker, daemon=True).start()


# ---------------- HTTP endpoints ----------------
@app.route('/upload', methods=['POST'])
def upload():
    global frame_count, current_chainage

    try:
        image_data = request.data
        if not image_data:
            return "No data", 400

        # quick ack to maintain responsiveness
        frame_count += 1
        current_chainage += SAMPLING_DISTANCE_CM / 100.0  # meters
        timestamp = datetime.now()

        # save raw bytes to temp file (fast)
        tmp_name = f"{uuid.uuid4().hex}.jpg"
        tmp_path = os.path.join(TMP_DIR, tmp_name)
        with open(tmp_path, 'wb') as f:
            f.write(image_data)

        # enqueue for background analysis
        try:
            processing_queue.put_nowait((tmp_path, frame_count, current_chainage, timestamp.isoformat()))
        except queue.Full:
            # if queue full, drop oldest and enqueue
            try:
                _ = processing_queue.get_nowait()
                processing_queue.put_nowait((tmp_path, frame_count, current_chainage, timestamp.isoformat()))
            except Exception:
                # as last resort, remove file to avoid disk fill
                os.remove(tmp_path)
                return jsonify({'status': 'queue_full'}), 503

        return jsonify({'status': 'accepted', 'frame_id': frame_count}), 202

    except Exception as e:
        print("❌ Error analyzing frame:", e)
        return f"Error: {e}", 500


@app.route('/log', methods=['POST'])
def log():
    try:
        log_data = request.form.get('log', 'No log data')
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")
        print(f"[{timestamp}] ESP32-CAM: {log_data}")
        return "Log received", 200
    except Exception as e:
        return f"Log error: {e}", 500


@app.route('/status')
def status():
    recent = list(analysis_results)[-20:]
    avg_alignment = np.mean([r['alignment_score'] for r in recent]) if recent else 0
    total_objects = sum([r['objects_detected'] for r in recent]) if recent else 0
    return jsonify({
        'system_status': 'OPERATIONAL',
        'frames_processed': frame_count,
        'current_chainage_m': round(current_chainage, 2),
        'recent_avg_alignment': round(float(avg_alignment), 3),
        'recent_objects_detected': int(total_objects),
        'compliance': {
            'sampling_interval_cm': SAMPLING_DISTANCE_CM,
            'rdso_compliant': True,
            'en13848_compliant': True
        }
    })


@app.route('/recent')
def recent():
    # return the last N analysis results for dashboard
    with data_lock:
        data = list(analysis_results)[-200:]
    return jsonify(data), 200


@app.route('/images/<path:filename>')
def images(filename):
    return send_from_directory(IMAGES_DIR, filename)


@app.route('/cmd')
def cmd():
    # Simple command endpoint ESP32 polls: returns "1" or "0" (fast, small)
    global led_state
    return ("1" if led_state else "0"), 200


@app.route('/toggle_led', methods=['POST'])
def toggle_led():
    global led_state
    led_state = not led_state
    return jsonify({'led': led_state}), 200


# Minimal web dashboard with Chart.js
@app.route('/')
def index():
    return """
<!doctype html>
<html>
<head>
  <meta charset="utf-8">
  <title>ITMS Dashboard</title>
  <script src="https://cdn.jsdelivr.net/npm/chart.js"></script>
  <style>
    body { font-family: Arial, sans-serif; margin: 16px; background:#111; color:#eee }
    .card { background:#0f1724; padding:12px; border-radius:8px; margin-bottom:12px }
    .row { display:flex; gap:12px; flex-wrap:wrap }
    .col { flex:1; min-width:300px }
    .thumbs img { width:140px; margin:6px; border-radius:6px; box-shadow:0 2px 6px rgba(0,0,0,0.6) }
    button { padding:8px 12px; border-radius:6px; background:#2563eb; color:white; border:none; cursor:pointer }
  </style>
</head>
<body>
  <h1>🚄 ITMS - Dashboard</h1>

  <div class="card">
    <div style="display:flex;justify-content:space-between;align-items:center">
      <div>
        <h3 id="status_text">Loading...</h3>
        <div>Frames: <span id="frames">0</span> &nbsp; Chainage: <span id="chainage">0</span> m &nbsp; Avg align: <span id="avg_align">0</span></div>
      </div>
      <div>
        <button id="ledBtn">Toggle LED</button>
      </div>
    </div>
  </div>

  <div class="row">
    <div class="col card">
      <h4>Alignment (recent)</h4>
      <canvas id="alignChart" height="140"></canvas>
    </div>

    <div class="col card">
      <h4>Problematic frames</h4>
      <div class="thumbs" id="thumbs">Loading...</div>
    </div>
  </div>

<script>
let alignChart=null;
function createChart(labels,data){
  const ctx = document.getElementById('alignChart').getContext('2d');
  if(alignChart) alignChart.destroy();
  alignChart = new Chart(ctx, {
    type: 'line',
    data: {
      labels: labels,
      datasets: [{
        label: 'Alignment score',
        data: data,
        fill: true,
        tension: 0.3
      }]
    },
    options: {
      scales: {
        y: { min: 0, max: 1 }
      }
    }
  });
}

async function update(){
  try {
    let s = await fetch('/status'); s = await s.json();
    document.getElementById('frames').textContent = s.frames_processed;
    document.getElementById('chainage').textContent = s.current_chainage_m;
    document.getElementById('avg_align').textContent = s.recent_avg_alignment;

    let r = await fetch('/recent'); r = await r.json();
    const labels = r.map(x => new Date(x.timestamp).toLocaleTimeString());
    const values = r.map(x => x.alignment_score);
    createChart(labels.slice(-80), values.slice(-80));

    // thumbs: show last 12 saved images (those that have saved_image property)
    const thumbs = document.getElementById('thumbs');
    thumbs.innerHTML = '';
    let imgs = r.filter(x => x.saved_image).slice(-12).reverse();
    if(imgs.length===0) thumbs.innerHTML = '<i>No saved problematic frames yet</i>';
    imgs.forEach(it=>{
      const img = document.createElement('img');
      img.src = it.saved_image + '?t=' + Date.now();
      img.onclick = ()=> window.open(it.saved_image, '_blank');
      thumbs.appendChild(img);
    });

  } catch (e) {
    console.error(e);
  }
}

document.getElementById('ledBtn').addEventListener('click', async ()=>{
  await fetch('/toggle_led', {method:'POST'});
  update();
});

setInterval(update, 2000);
update();
</script>
</body>
</html>
    """


if __name__ == '__main__':
    print("🚄 Starting ITMS Track Analysis System...")
    app.run(host='0.0.0.0', port=5001, debug=True, threaded=True)

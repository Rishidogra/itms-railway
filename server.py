from flask import Flask, request
import cv2
import numpy as np
from datetime import datetime
import os

app = Flask(__name__)

# Create directory to save images
os.makedirs("captured_frames", exist_ok=True)

@app.route('/upload', methods=['POST'])
def upload():
    try:
        # Get the image data
        image_data = request.data
        
        # Convert to numpy array and decode
        nparr = np.frombuffer(image_data, np.uint8)
        frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        
        if frame is not None:
            # Save the frame with timestamp
            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]
            filename = f"captured_frames/frame_{timestamp}.jpg"
            cv2.imwrite(filename, frame)
            
            print(f"✅ Frame saved: {filename} - Size: {len(image_data)} bytes")
            
            # Try to display (but handle errors gracefully)
            try:
                cv2.imshow("ESP32-CAM Stream", frame)
                cv2.waitKey(1)  # Process GUI events
            except Exception as display_error:
                print(f"⚠️  Display error (this is normal on some systems): {display_error}")
            
            return "Frame received successfully", 200
        else:
            print("❌ Failed to decode image")
            return "Failed to decode image", 400
            
    except Exception as e:
        print(f"❌ Error processing frame: {e}")
        return f"Error: {e}", 500

@app.route('/log', methods=['POST'])
def log():
    try:
        log_data = request.form.get('log', 'No log data')
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")
        print(f"[{timestamp}] ESP32-CAM: {log_data}")
        return "Log received", 200
    except Exception as e:
        print(f"❌ Log error: {e}")
        return "Log error", 500

@app.route('/')
def index():
    return """
    <h1>ESP32-CAM Server</h1>
    <p>✅ Server is running!</p>
    <p>Images are being saved to: captured_frames/</p>
    <p>Check the terminal for live updates.</p>
    """

if __name__ == '__main__':
    print("🚀 Starting ESP32-CAM Flask Server...")
    print("📁 Images will be saved to: captured_frames/")
    print("🌐 Access web interface at: http://localhost:5001")
    
    # Try to initialize OpenCV display (but don't crash if it fails)
    try:
        cv2.namedWindow("ESP32-CAM Stream", cv2.WINDOW_NORMAL)
        print("✅ OpenCV display ready")
    except Exception as e:
        print(f"⚠️  OpenCV display not available: {e}")
        print("📸 Images will still be saved to disk")
    
    app.run(host='0.0.0.0', port=5001, debug=True)

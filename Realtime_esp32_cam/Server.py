from flask import Flask, request, jsonify
import os
from datetime import datetime

app = Flask(__name__)

# Route trang chủ - để test server có chạy không
@app.route('/', methods=['GET'])
def home():
    return """
    <html>
    <head><title>ESP32-CAM Ball Tracking Server</title></head>
    <body>
        <h1>ESP32-CAM Ball Tracking Server</h1>
        <p>Server đang chạy!</p>
        <p><a href="/upload">Test POST endpoint</a></p>
        <p><a href="/data">Xem dữ liệu đã nhận</a></p>
        <p><a href="/status">Trạng thái server</a></p>
    </body>
    </html>
    """

# Route nhận tọa độ bóng từ ESP32-CAM (POST)
@app.route('/upload', methods=['POST'])
def upload_data():
    try:
        data = request.form
        x = data.get('x')
        y = data.get('y')
        
        if x is None or y is None:
            return jsonify({"error": "Missing x or y parameter"}), 400
        
        # In tọa độ nhận được ra console
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        print(f"[{timestamp}] Received ball position: X={x}, Y={y}")
        
        # Lưu dữ liệu vào file
        with open("ball_positions.csv", "a") as file:
            file.write(f"{timestamp},{x},{y}\n")
        
        return jsonify({
            "status": "success",
            "message": "Data received successfully",
            "x": x,
            "y": y
        }), 200
        
    except Exception as e:
        print(f"Error processing request: {str(e)}")
        return jsonify({"error": str(e)}), 500

# Route GET để test endpoint (không cần thiết nhưng hữu ích để debug)
@app.route('/upload', methods=['GET'])
def upload_get():
    return """
    <html>
    <head><title>Upload Endpoint</title></head>
    <body>
        <h1>Upload Endpoint</h1>
        <p>Endpoint này chỉ chấp nhận POST request từ ESP32-CAM</p>
        <p>Để test, bạn có thể dùng curl hoặc Postman:</p>
        <pre>curl -X POST http://localhost:5000/upload -d "x=100&y=200"</pre>
    </body>
    </html>
    """

# Route xem dữ liệu đã nhận
@app.route('/data', methods=['GET'])
def view_data():
    try:
        if not os.path.exists("ball_positions.csv"):
            return """
            <html>
            <head><title>No Data</title></head>
            <body>
                <h1>Chưa có dữ liệu</h1>
                <p>Chưa có dữ liệu nào được gửi từ ESP32-CAM</p>
                <p><a href="/">Về trang chủ</a></p>
            </body>
            </html>
            """
        
        with open("ball_positions.csv", "r") as file:
            lines = file.readlines()
        
        # Bỏ qua dòng header và lọc dữ liệu thực tế
        data_lines = []
        for line in lines:
            line = line.strip()
            # Bỏ qua dòng header và dòng trống
            if line and not line.startswith("timestamp") and line != "timestamp,x,y":
                parts = line.split(',')
                if len(parts) >= 3:
                    # Kiểm tra xem có phải là số không (bỏ qua header nếu có)
                    try:
                        # Thử parse x và y thành số để đảm bảo không phải header
                        float(parts[1])
                        float(parts[2])
                        data_lines.append(parts)
                    except ValueError:
                        # Nếu không parse được số thì bỏ qua (có thể là header khác)
                        continue
        
        # Nếu không có dữ liệu thực tế
        if len(data_lines) == 0:
            return """
            <html>
            <head>
                <title>No Data</title>
                <style>
                    body { font-family: Arial, sans-serif; margin: 20px; }
                </style>
            </head>
            <body>
                <h1>Chưa có dữ liệu</h1>
                <p>File CSV chỉ có header, chưa có dữ liệu tọa độ thực tế nào được gửi từ ESP32-CAM.</p>
                <p>Hãy đảm bảo ESP32 đang chạy và gửi dữ liệu đến server.</p>
                <p><a href="/">Về trang chủ</a> | <a href="/status">Kiểm tra trạng thái</a></p>
            </body>
            </html>
            """
        
        html = """
        <html>
        <head>
            <title>Ball Position Data</title>
            <style>
                body { font-family: Arial, sans-serif; margin: 20px; }
                table { border-collapse: collapse; width: 100%; }
                th, td { border: 1px solid #ddd; padding: 8px; text-align: left; }
                th { background-color: #4CAF50; color: white; }
                tr:nth-child(even) { background-color: #f2f2f2; }
            </style>
        </head>
        <body>
            <h1>Dữ liệu tọa độ bóng đã nhận</h1>
            <p>Tổng số bản ghi: """ + str(len(data_lines)) + """</p>
            <table>
                <tr>
                    <th>Thời gian</th>
                    <th>X</th>
                    <th>Y</th>
                </tr>
        """
        
        # Hiển thị 50 bản ghi cuối cùng (đã bỏ header)
        for parts in data_lines[-50:]:
            html += f"<tr><td>{parts[0]}</td><td>{parts[1]}</td><td>{parts[2]}</td></tr>"
        
        html += """
            </table>
            <p><a href="/">Về trang chủ</a></p>
        </body>
        </html>
        """
        
        return html
        
    except Exception as e:
        return f"<html><body><h1>Error</h1><p>{str(e)}</p></body></html>", 500

# Route kiểm tra trạng thái server
@app.route('/status', methods=['GET'])
def status():
    data_count = 0
    if os.path.exists("ball_positions.csv"):
        with open("ball_positions.csv", "r") as file:
            data_count = len(file.readlines())
    
    return jsonify({
        "status": "running",
        "endpoint": "/upload",
        "method": "POST",
        "total_records": data_count,
        "server_ip": "0.0.0.0",
        "port": 5000
    })

if __name__ == "__main__":
    # Tạo file CSV nếu chưa tồn tại
    if not os.path.exists("ball_positions.csv"):
        with open("ball_positions.csv", "w") as file:
            file.write("timestamp,x,y\n")
    
    print("=" * 50)
    print("ESP32-CAM Ball Tracking Server")
    print("=" * 50)
    print("Server đang chạy tại:")
    print("  - Local:   http://localhost:5000")
    print("  - Network: http://0.0.0.0:5000")
    print("  - Endpoint: POST http://172.20.10.3:5000/upload")
    print("=" * 50)
    
    # Lắng nghe trên tất cả các interface và port 5000
    app.run(host='0.0.0.0', port=5000, debug=True)

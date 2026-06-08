from fastapi import FastAPI
from pydantic import BaseModel
from fastapi.responses import JSONResponse
from typing import List, Optional
from fastapi import WebSocket
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse, Response
import asyncio, time, csv, os 

app = FastAPI()

latest_espnow_data = []

connected_clients: List[WebSocket] = []

p_command_d_mode: Optional[dict] = None

p_command_timestamp = 0.0

#demo mode movement dictionary [thumb, index, middle, ring, pinky] = finger [roll, pitch, yaw]=wrist

MOVES_DEMO_MODE = {
    "openHand": {"finger_deg": [20, 20, 20, 20, 20 ], "wrist_deg": [90, 90, 90]},
    "closeHand": {"finger_deg": [160, 160, 160, 160, 160], "wrist_deg": [90, 90, 90]},
    "pointing": {"finger_deg": [180, 0, 180, 180, 180], "wrist_deg": [90, 90, 90]},
    "thumbsUp": {"finger_deg": [0, 180, 180, 180, 180], "wrist_deg": [90, 90, 0]}, 
    "peaceOutSign": {"finger_deg": [180, 0, 0, 180, 180], "wrist_deg":[90, 0, 90]},
    "handWave": {"finger_deg": [0, 0, 0, 0, 0], "wrist_deg":[45, 0, 90]}
}

#edit
DEMO_MODE_MOVES_FRAME = {
    "handWave": [
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 45, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 45, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]}
    ],
    "peaceOutSign": [
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 160, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 160, 160, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 160, 160, 160], "wrist_movement":[90, 90, 90]},
        #{"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]} #Monday edit
    ],
    "thumbsUp": [
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 160, 90]},
        {"finger_movement":[160, 160, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 160, 20, 160, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 160, 20, 160, 160], "wrist_movement":[90, 90, 90]},
        #{"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]} #Monday edit
    ],
    "pointing": [
        {"finger_movement":[160, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 20, 160, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 20, 160, 160, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 20, 160, 160, 160], "wrist_movement":[90, 90, 90]},
        #{"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]} #Monday edit
    ],
    "closeHand": [
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 160, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 160, 160, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 160, 160, 160, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[160, 160, 160, 160, 160], "wrist_movement":[90, 90, 90]},
        #{"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]} #Monday edit
    ],
    "openHand": [
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]},
        {"finger_movement":[20, 20, 20, 20, 20], "wrist_movement":[90, 90, 90]}
    ]
} 

class ProstheticArmData(BaseModel):
    flex_adc: List[int] 
    servo_wrist_ang: List[int]
    gesture: int
    calib_rating: bool = False
    calib_clock: int = 0
    espnow_latency_ms: int = 0
    sender_time_stamp: int = 0

class GraphResponse(BaseModel):
    flex_ADC: List[int]

class ArmModeUpdate(BaseModel):
    arm_mode: str

class DemoModeUpdate(BaseModel):
    demo_move: str

app.mount("/static", StaticFiles(directory="static"), name="static")

@app.get("/")
async def get_webpage():
    return FileResponse("templates/index.html")

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    connected_clients.append(websocket)
    try:
        while True:
            await websocket.receive_text()
    except:
        connected_clients.remove(websocket)

INFORMATION_LOG = "espnow_latency_hand.csv"

@app.post("/sensor_data")
async def prosthetic_arm_data(arm_request:ProstheticArmData):
    print("Received: ")
    for key, value in arm_request.dict().items():
        print(f" {key}: {value}")

    existing_file = os.path.isfile(INFORMATION_LOG)
    with open(INFORMATION_LOG, "a", newline="") as f:
        writer = csv.writer(f)
        if not existing_file:
            writer.writerow(["timestamp", "espnow_latency_ms", "gesture"])
        writer.writerow([
            round(time.time(), 4), arm_request.espnow_latency_ms, arm_request.gesture])

    latest_espnow_data.clear()
    latest_espnow_data.append(arm_request)
    
    if len(latest_espnow_data)>50:
        latest_espnow_data.pop(0)
    
    #latest_espnow_data.clear()

    if current_mode == "LEARNING": #edit Saturday
        for client in connected_clients:
            await client.send_json(arm_request.dict())

    return JSONResponse(status_code=200, content={"status":"ok","sender_time_stamp":arm_request.sender_time_stamp})

@app.get("/sensor_data")
async def get_prosthetic_data():
    if not latest_espnow_data:
        return JSONResponse(status_code=404, content={"error": "No data yet"})
    return latest_espnow_data[-1].dict()

current_mode = "LEARNING"

@app.post("/mode")
async def arm_mode_update(update: ArmModeUpdate):
    global current_mode
    current_mode = update.arm_mode
    print(f"Mode switched to: {current_mode}")

    for client in connected_clients:
        await client.send_json({"mode":current_mode})
    
    return JSONResponse(status_code=200, content={"status": "ok"})

@app.get("/mode")
async def get_arm_mode():
    global current_mode

    if current_mode is None:
        return Response(status_code=204)
    
    #set_mode = current_mode  # edit Saturday
    #current_mode = None      # edit Saturday

    return JSONResponse(status_code=200, content={"status":"ok", "mode": current_mode}) #edit Saturday

@app.post("/demo_command")
async def demo_mode_update(demo_cmd: DemoModeUpdate):
    global p_command_d_mode
    global p_command_timestamp

    if demo_cmd.demo_move not in MOVES_DEMO_MODE and demo_cmd.demo_move not in DEMO_MODE_MOVES_FRAME: #edit
        return JSONResponse(status_code=400, content={"error": f"Unknown move: {demo_cmd.demo_move}"})
    
    
    #edit
    if demo_cmd.demo_move in DEMO_MODE_MOVES_FRAME:
        asyncio.create_task(execute_demo_mode_command(DEMO_MODE_MOVES_FRAME[demo_cmd.demo_move]))
        return JSONResponse(status_code=200, content={"status":"OK", "movement":demo_cmd.demo_move})
    
    #edit
    #if demo_cmd.demo_move == "handWave":
    #    asyncio.create_task(handwave_function())
    #    return JSONResponse(status_code=200, content={"status": "OK","movement":"handWave"})
    
    p_command_d_mode = {
        #edit
        #"demo_movement": demo_cmd.demo_move,
        "finger_movement": MOVES_DEMO_MODE[demo_cmd.demo_move]["finger_deg"],
        "wrist_movement": MOVES_DEMO_MODE[demo_cmd.demo_move]["wrist_deg"]
    }
    p_command_timestamp = time.time()

    print(f"Chosen Demo Command: {demo_cmd.demo_move}")
    print(f"Sent finger angles: {p_command_d_mode['finger_movement']}")
    print(f"Sent wrist angles: {p_command_d_mode['wrist_movement']}")

    for client in connected_clients:
        await client.send_json({"demo_move": demo_cmd.demo_move})
    
    return JSONResponse(status_code=200, content={"status": "OK", "movement": demo_cmd.demo_move})

@app.get("/demo_command")
async def get_demo_command():
    global p_command_d_mode, p_command_timestamp

    if p_command_d_mode is None:
        return Response(status_code=204)
    
    if time.time() - p_command_timestamp > 60.0:  #Monday Edit
        #send_cmd = p_command_d_mode
        p_command_d_mode = None 
        return Response(status_code=204)

    
    #cmd = p_command_d_mode
    #p_command_d_mode = None

     ##edit
    #if "demo_movement" in cmd:
        #del cmd["demo_movement"]

    return JSONResponse(status_code=200, content=p_command_d_mode)#edit

async def handwave_function():
    frames = [
        {"finger_movement": [0, 0, 0, 0, 0], "wrist_movement": [90, 90, 90]},
        {"finger_movement": [0, 0, 0, 0, 0], "wrist_movement": [45, 90, 90]},
        {"finger_movement": [0, 0, 0, 0, 0], "wrist_movement": [90, 90, 90]},
        {"finger_movement": [0, 0, 0, 0, 0], "wrist_movement": [45, 90, 90]},
        {"finger_movement": [0, 0, 0, 0, 0], "wrist_movement": [90, 90, 90]}
    ]
    global p_command_d_mode, p_command_timestamp #edit
    for frame in frames:
        p_command_d_mode = frame
        #edit
        p_command_timestamp = time.time()
        await asyncio.sleep(0.5)

#edit 
async def execute_demo_mode_command(frames:list, delay: float = 0.5, hold: bool=True):
    global p_command_d_mode, p_command_timestamp
    print(f"Starting execute demo mode command with{len(frames)}frames, delay={delay}")
    for i, frame in enumerate(frames):
    #for frame in frames:
        p_command_d_mode = frame
        p_command_timestamp = time.time()
        print(f"Set frame{i}: {frame}")

        await asyncio.sleep(delay)

        print(f"Woke up like this {i}")
        
    if not hold:     # Monday edit 
        p_command_d_mode = None 
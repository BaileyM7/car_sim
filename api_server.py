"""
FastAPI server for car simulation control.

Exposes a POST endpoint to send raw commands to the simulation
via the multiprocessing queue.

Usage:
    This module is intended to be used via sim_bridge.py --api mode.
    
    Example requests:
        POST /command {"command": "throttle_0.8"}
        POST /command {"command": "steer_-0.5"}
        POST /command {"command": "brake_1.0"}
        POST /command {"command": "reset"}
"""
from multiprocessing import Queue
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel
import uvicorn

from lib.car_actions import control_cmd_gen


app = FastAPI(
    title="Car Simulation API",
    description="Control the car simulation via HTTP requests",
    version="1.0.0",
)

# Global queue reference - set by run_api_server()
_command_queue: Queue = None


class CommandRequest(BaseModel):
    """Request body for the command endpoint."""
    command: str

    class Config:
        json_schema_extra = {
            "examples": [
                {"command": "throttle_0.8"},
                {"command": "steer_-0.5"},
                {"command": "brake_1.0"},
                {"command": "reset"},
            ]
        }


class CommandResponse(BaseModel):
    """Response from the command endpoint."""
    status: str
    command: str


@app.get("/")
def root():
    """Health check endpoint."""
    return {"status": "ok", "message": "Car Simulation API is running"}


@app.post("/command", response_model=CommandResponse)
def send_command(request: CommandRequest):
    """
    Send a raw command to the car simulation.
    
    Supported commands:
    - steer_{value}: Steering from -1.0 (left) to 1.0 (right)
    - throttle_{value}: Acceleration from 0.0 to 1.0
    - brake_{value}: Braking from 0.0 to 1.0
    - reset: Reset the simulation
    - quit: Exit the simulation
    """
    if _command_queue is None:
        raise HTTPException(status_code=503, detail="Command queue not initialized")
    
    cmd = request.command.strip()
    if not cmd:
        raise HTTPException(status_code=400, detail="Command cannot be empty")
    
    # Put the command in the queue
    _command_queue.put(control_cmd_gen(cmd))
    
    return CommandResponse(status="ok", command=cmd)


def run_api_server(queue: Queue, host: str = "0.0.0.0", port: int = 8000):
    """
    Run the FastAPI server with the given command queue.
    
    Args:
        queue: Multiprocessing queue to send commands to SimBridge
        host: Host to bind to (default: 0.0.0.0 for ngrok compatibility)
        port: Port to listen on (default: 8000)
    """
    global _command_queue
    _command_queue = queue
    
    print("\n" + "=" * 60)
    print("Car Simulation API Server")
    print("=" * 60)
    print(f"\nServer running at http://{host}:{port}")
    print("\nEndpoints:")
    print("  GET  /        - Health check")
    print("  POST /command - Send command to simulation")
    print("\nExample usage with curl:")
    print(f'  curl -X POST http://localhost:{port}/command \\')
    print('       -H "Content-Type: application/json" \\')
    print('       -d \'{"command": "throttle_0.8"}\'')
    print("BAILEY, install ngrok at https://ngrok.com/download/windows")
    print("\nTo expose via ngrok:")
    print(f"  ngrok http {port}")
    print("=" * 60 + "\n")
    
    uvicorn.run(app, host=host, port=port, log_level="info")

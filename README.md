# OR Service

A FastAPI-based route optimization service using Google OR-Tools for optimizing bin collection routes.

## Features

- Optimize routes for bin collection based on driver location and bin positions
- Uses OR-Tools constraint solver for efficient path finding
- RESTful API with automatic Swagger documentation

## Installation

1. Clone or download the project.
2. Install dependencies:
   ```
   pip install -r requirements.txt
   ```

## Running the Application

Start the server with:
```
uvicorn app:app --reload
```

The API will be available at `http://localhost:8000`.

## API Documentation

- Swagger UI: `http://localhost:8000/docs`
- ReDoc: `http://localhost:8000/redoc`

## Usage

Send a POST request to `/optimize` with JSON data:

```json
{
  "driverLocation": {
    "lat": 0.0,
    "lng": 0.0
  },
  "bins": [
    {
      "id": "bin1",
      "lat": 1.0,
      "lng": 1.0
    }
  ]
}
```

Response:
```json
{
  "bins": [
    {
      "id": "bin1",
      "lat": 1.0,
      "lng": 1.0
    }
  ]
}
```

## Dependencies

- FastAPI
- Uvicorn
- OR-Tools
- NumPy
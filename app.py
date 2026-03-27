from fastapi import FastAPI
from pydantic import BaseModel, Field, field_validator
from typing import List
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp
import math

app = FastAPI()

# ----------- Models -----------

class Location(BaseModel):
    lat: float = Field(..., ge=-90, le=90)
    lng: float = Field(..., ge=-180, le=180)

class Bin(BaseModel):
    id: str
    lat: float = Field(..., ge=-90, le=90)
    lng: float = Field(..., ge=-180, le=180)

class RouteRequest(BaseModel):
    driverLocation: Location
    bins: List[Bin]

# ----------- Helpers -----------

def distance(a, b):
    # Haversine distance for better accuracy with lat/lng coordinates
    R = 6371  # Earth radius in km
    lat1, lon1 = math.radians(a[0]), math.radians(a[1])
    lat2, lon2 = math.radians(b[0]), math.radians(b[1])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a_val = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
    c = 2 * math.atan2(math.sqrt(a_val), math.sqrt(1 - a_val))
    return int(R * c * 1000)  # Distance in meters, scaled to int

# ----------- Route Optimization -----------

@app.post("/optimize")
def optimize_route(data: RouteRequest):
    if not data.bins:
        return {"bins": []}

    locations = [(data.driverLocation.lat, data.driverLocation.lng)]
    for b in data.bins:
        locations.append((b.lat, b.lng))

    manager = pywrapcp.RoutingIndexManager(len(locations), 1, 0)
    routing = pywrapcp.RoutingModel(manager)

    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return distance(locations[from_node], locations[to_node])

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    )

    solution = routing.SolveWithParameters(search_parameters)

    if not solution:
        return {"bins": data.bins}

    index = routing.Start(0)
    ordered_bins = []

    while not routing.IsEnd(index):
        node = manager.IndexToNode(index)
        if node != 0:
            ordered_bins.append(data.bins[node - 1])
        index = solution.Value(routing.NextVar(index))

    return {"bins": ordered_bins}

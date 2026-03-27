from fastapi import FastAPI
from pydantic import BaseModel
from typing import List
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp
import math

app = FastAPI()

# ----------- Models -----------

class Location(BaseModel):
    lat: float
    lng: float

class Bin(BaseModel):
    id: str
    lat: float
    lng: float

class RouteRequest(BaseModel):
    driverLocation: Location
    bins: List[Bin]

# ----------- Helpers -----------

def distance(a, b):
    return int(math.hypot(a[0] - b[0], a[1] - b[1]) * 100000)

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

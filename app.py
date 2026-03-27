from fastapi import FastAPI
from pydantic import BaseModel, Field, field_validator
from typing import List
from ortools.constraint_solver import routing_enums_pb2
from ortools.constraint_solver import pywrapcp
import math

# ----------- Constants -----------
EARTH_RADIUS_KM = 6371  # Earth radius in kilometers
DISTANCE_TO_METERS_SCALE = 1000  # Convert km to meters

app = FastAPI()

# ----------- Models -----------

class Location(BaseModel):
    """Geographic location with latitude and longitude."""
    lat: float = Field(..., ge=-90, le=90, description="Latitude")
    lng: float = Field(..., ge=-180, le=180, description="Longitude")

class Bin(BaseModel):
    """Waste bin location with ID and coordinates."""
    id: str
    lat: float = Field(..., ge=-90, le=90, description="Latitude")
    lng: float = Field(..., ge=-180, le=180, description="Longitude")

class RouteRequest(BaseModel):
    """Request to optimize route for waste collection."""
    driverLocation: Location
    bins: List[Bin]

class RouteResponse(BaseModel):
    """Optimized route with ordered bins."""
    bins: List[Bin]

# ----------- Helpers -----------

def distance(a, b):
    """
    Calculate Haversine distance between two geographic coordinates.
    
    Args:
        a: Tuple of (latitude, longitude) for point A
        b: Tuple of (latitude, longitude) for point B
    
    Returns:
        Distance in meters as integer
    """
    lat1, lon1 = math.radians(a[0]), math.radians(a[1])
    lat2, lon2 = math.radians(b[0]), math.radians(b[1])
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    haversine_a = math.sin(dlat/2)**2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon/2)**2
    c = 2 * math.atan2(math.sqrt(haversine_a), math.sqrt(1 - haversine_a))
    return int(EARTH_RADIUS_KM * c * DISTANCE_TO_METERS_SCALE)

# ----------- Route Optimization -----------

@app.post("/optimize", response_model=RouteResponse)
def optimize_route(data: RouteRequest):
    """
    Optimize waste collection route using OR-Tools solver.
    
    Uses the traveling salesman problem solver to find an efficient route
    starting from the driver's location, visiting all bins, and minimizing
    total distance traveled.
    
    Args:
        data: Route request with driver location and bins
    
    Returns:
        RouteResponse with bins ordered for optimal collection
    """
    if not data.bins:
        return RouteResponse(bins=[])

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
        return RouteResponse(bins=data.bins)

    index = routing.Start(0)
    ordered_bins = []

    while not routing.IsEnd(index):
        node = manager.IndexToNode(index)
        if node != 0:
            ordered_bins.append(data.bins[node - 1])
        index = solution.Value(routing.NextVar(index))

    return RouteResponse(bins=ordered_bins)

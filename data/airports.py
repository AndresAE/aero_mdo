airport_data = {
    "Dallas/Fort Worth International Airport (DFW)": {
        "latitude": 32.8998,
        "longitude": -97.0403,
        "longest_runway": 13401
    },
    "Chicago O'Hare International Airport (ORD)": {
        "latitude": 41.9742,
        "longitude": -87.9073,
        "longest_runway": 13000
    },
    "Denver International Airport (DEN)": {
        "latitude": 39.8561,
        "longitude": -104.6737,
        "longest_runway": 16000
    },
    # ... and so on for the remaining 97 airports
}

# Example: Accessing data for Dallas/Fort Worth International Airport
print("DFW Latitude:", airport_data["Dallas/Fort Worth International Airport (DFW)"]["latitude"])
print("DFW Longitude:", airport_data["Dallas/Fort Worth International Airport (DFW)"]["longitude"])
print("DFW Longest Runway:", airport_data["Dallas/Fort Worth International Airport (DFW)"]["longest_runway"])

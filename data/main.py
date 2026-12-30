boeing_airliners = {
    "Boeing 737 MAX 8": {
        "Passenger Capacity": 162,
        "Range (nautical miles)": 3850,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 189200
    },
    "Boeing 737 MAX 9": {
        "Passenger Capacity": 178,
        "Range (nautical miles)": 3550,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 194700
    },
    "Boeing 737 MAX 10": {
        "Passenger Capacity": 220,
        "Range (nautical miles)": 3300,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 198500
    },
    "Boeing 787-8 Dreamliner": {
        "Passenger Capacity": 242,
        "Range (nautical miles)": 7355,
        "Cruise Mach Speed": 0.85,
        "Max Takeoff Weight (lbs)": 502500
    },
    "Boeing 787-9 Dreamliner": {
        "Passenger Capacity": 296,
        "Range (nautical miles)": 7565,
        "Cruise Mach Speed": 0.85,
        "Max Takeoff Weight (lbs)": 560000
    },
    "Boeing 787-10 Dreamliner": {
        "Passenger Capacity": 336,
        "Range (nautical miles)": 6330,
        "Cruise Mach Speed": 0.85,
        "Max Takeoff Weight (lbs)": 560000
    },
    "Boeing 777-8X": {
        "Passenger Capacity": 395,
        "Range (nautical miles)": 8745,
        "Cruise Mach Speed": 0.84,
        "Max Takeoff Weight (lbs)": 775000
    },
    "Boeing 777-9X": {
        "Passenger Capacity": 426,
        "Range (nautical miles)": 7285,
        "Cruise Mach Speed": 0.84,
        "Max Takeoff Weight (lbs)": 775000
    }
}

airbus_airliners = {
    "A220": {
        "Passenger Capacity": 160,
        "Range (nautical miles)": 3450,
        "Cruise Mach Speed": 0.82,
        "Max Takeoff Weight (lbs)": 141000
    },
    "A319neo": {
        "Passenger Capacity": 160,
        "Range (nautical miles)": 3750,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 144000
    },
    "A320neo": {
        "Passenger Capacity": 240,
        "Range (nautical miles)": 3300,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 174200
    },
    "A321neo": {
        "Passenger Capacity": 244,
        "Range (nautical miles)": 4000,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 206000
    },
    "A330-800neo": {
        "Passenger Capacity": 257,
        "Range (nautical miles)": 7500,
        "Cruise Mach Speed": 0.82,
        "Max Takeoff Weight (lbs)": 242000
    },
    "A330-900neo": {
        "Passenger Capacity": 287,
        "Range (nautical miles)": 7200,
        "Cruise Mach Speed": 0.82,
        "Max Takeoff Weight (lbs)": 251000
    },
    "A350-900": {
        "Passenger Capacity": 440,
        "Range (nautical miles)": 8100,
        "Cruise Mach Speed": 0.85,
        "Max Takeoff Weight (lbs)": 602000
    },
    "A350-1000": {
        "Passenger Capacity": 440,
        "Range (nautical miles)": 8700,
        "Cruise Mach Speed": 0.85,
        "Max Takeoff Weight (lbs)": 710000
    },
    "A380-800": {
        "Passenger Capacity": 853,
        "Range (nautical miles)": 8000,
        "Cruise Mach Speed": 0.85,
        "Max Takeoff Weight (lbs)": 1_234_000
    }
}

embraer_airliners = {
    "Embraer E170": {
        "Passenger Capacity": 76,
        "Range (nautical miles)": 2100,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 73000
    },
    "Embraer E175": {
        "Passenger Capacity": 88,
        "Range (nautical miles)": 2200,
        "Cruise Mach Speed": 0.78,
        "Max Takeoff Weight (lbs)": 82000
    },
    "Embraer E190": {
        "Passenger Capacity": 96,
        "Range (nautical miles)": 2400,
        "Cruise Mach Speed": 0.82,
        "Max Takeoff Weight (lbs)": 110892
    },
    "Embraer E195": {
        "Passenger Capacity": 124,
        "Range (nautical miles)": 2300,
        "Cruise Mach Speed": 0.82,
        "Max Takeoff Weight (lbs)": 114000
    }
}



import matplotlib.pyplot as plt

boeing_capacity = [data["Passenger Capacity"] for data in boeing_airliners.values()]
boeing_range = [data["Range (nautical miles)"] for data in boeing_airliners.values()]

airbus_capacity = [data["Passenger Capacity"] for data in airbus_airliners.values()]
airbus_range = [data["Range (nautical miles)"] for data in airbus_airliners.values()]

embraer_capacity = [data["Passenger Capacity"] for data in embraer_airliners.values()]
embraer_range = [data["Range (nautical miles)"] for data in embraer_airliners.values()]

# Create the scatter plot
plt.figure(figsize=(10, 6))
plt.scatter(boeing_range, boeing_capacity, label="Boeing", color="b", marker="o")
plt.scatter(airbus_range, airbus_capacity, label="Airbus", color="r", marker="s")
plt.scatter(embraer_range, embraer_capacity, label="Embraer", color="g", marker="^")
plt.title("Passenger Capacity vs. Range for Boeing, Airbus, and Embraer Airliners")
plt.xlabel("Range (nautical miles)")
plt.ylabel("Passenger Capacity")
plt.legend()
plt.grid(True)
plt.tight_layout()

# Show the plot
plt.show()

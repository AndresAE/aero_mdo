import folium

# Define the location (latitude and longitude) and the radius of the circle
latitude = 34.0522
longitude = -118.2437
radius = 3000*6076/3.28  # in meters

# Create a map centered around the specified location
m = folium.Map(location=[latitude, longitude], zoom_start=13)

# Add a circle to the map to represent the range
folium.Circle(
    location=[latitude, longitude],
    radius=radius,
    color='blue',
    fill=True,
    fill_color='blue'
).add_to(m)

# Save the map to an HTML file
m.save('range_circle_map.html')

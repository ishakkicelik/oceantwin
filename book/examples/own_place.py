"""A place of your own with its climate, without a change in the program."""
from oceantwin_core.places import places, climate

places()['my_bay'] = {
    'title': 'My bay', 'map': 'my_bay.asc', 'zero': 0.0, 'depth': 14, 'visibility': 6,
    'hs': [0.9, 0.9, 0.8, 0.6, 0.5, 0.4, 0.4, 0.4, 0.5, 0.6, 0.8, 0.9],
    'tp': [5.5, 5.5, 5.2, 4.8, 4.5, 4.2, 4.2, 4.2, 4.5, 4.8, 5.2, 5.5],
    'waves_from': [270] * 12, 'wind': [6, 6, 5, 5, 4, 4, 4, 4, 4, 5, 5, 6], 'wind_from': [280] * 12,
    'temperature': [9, 9, 10, 12, 16, 20, 23, 24, 22, 18, 14, 11],
    'tide': {'constants': {'M2': [0.4, 30.0], 'S2': [0.12, 65.0], 'K1': [0.05, 190.0]}}}

ocean, level = climate('my_bay', '2027-07-15 14:00')
print(ocean['waves'], ocean['temperature'], level)

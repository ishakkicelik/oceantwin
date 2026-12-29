"""Writes a small map of an invented bay as an ESRI ASCII grid: my_bay.asc"""
import numpy as np

cell = 10.0                                   # m
north, east = np.meshgrid(np.arange(1000, -1001, -cell), np.arange(-1000, 1001, cell), indexing='ij')
shore = 600.0 - 250.0 * np.cos(np.pi * north / 1000.0)    # the bay opens to the west
height = np.clip(-0.02 * (shore - east), -14.0, 12.0)     # the ground rises 2 m in 100 m
shoal = 9.0 * np.exp(-((north - 150.0) ** 2 + (east - 60.0) ** 2) / 120.0 ** 2)
height = np.minimum(height + shoal, np.where(height > 0, height, -1.5))

with open('my_bay.asc', 'w') as f:
    f.write(f'ncols {height.shape[1]}\nnrows {height.shape[0]}\n')
    f.write(f'xllcenter 500000\nyllcenter 4540000\ncellsize {cell}\nnodata_value -9999\n')
    np.savetxt(f, height, fmt='%.2f')         # the first row is the northern one

filepath = '/home/rishi/Downloads/3D/model_1.gcode';
Toolpath_data = gCodeReader(filepath, 0.5, 0.5, 1, 1);
X_Coordinates = Toolpath_data(:, 1);
Y_Coordinates = Toolpath_data(:, 2);
Z_Coordinates = Toolpath_data(:, 3);

clc;
clear;
close all;

%% FLIR Lepton 3.5 Camera Specifications
horizontal_FOV_deg = 57;
horizontal_pixels = 160;
vertical_pixels = 120;
pixel_pitch_um = 12;
focal_length_mm = 1.77;

%% MOB Head Dimensions
% Approximate head as a circle viewed from above
head_diameter_m = 0.15;

%% Altitude Range
altitudes_m = 1:15;

%% Pixel Size Calculations
IFOV_rad = (pixel_pitch_um * 1e-6) / ...
           (focal_length_mm * 1e-3);

% Image footprint at each altitude
footprint_width_m = 2 .* altitudes_m .* ...
                    tand(horizontal_FOV_deg / 2);

% Ground sampling distance (m/pixel)
GSD_m = footprint_width_m ./ horizontal_pixels;

%% MOB Head Pixel Calculations

% Number of pixels across head diameter
head_diameter_pixels = head_diameter_m ./ GSD_m;

% Total projected pixel area assuming circular head
head_area_pixels = pi .* ...
                   (head_diameter_pixels ./ 2).^2;

%% Display Results
results = table( ...
    altitudes_m', ...
    footprint_width_m', ...
    GSD_m' * 100, ...
    head_diameter_pixels', ...
    head_area_pixels', ...
    'VariableNames', { ...
    'Altitude_m', ...
    'Footprint_m', ...
    'Pixel_Size_cm', ...
    'Head_Diameter_Pixels', ...
    'Head_Area_Pixels'});

disp('MOB HEAD PIXEL ANALYSIS');
disp(results);

%% Plot Head Diameter Pixels vs Altitude
figure;

plot(altitudes_m, head_diameter_pixels, '-o', ...
     'LineWidth', 1.5);

grid on;
xlabel('Altitude (m)');
ylabel('Pixels Across MOB Head');
title('MOB Head Pixel Diameter vs. Altitude');

%% Plot Total Head Pixel Area vs Altitude
figure;

plot(altitudes_m, head_area_pixels, '-o', ...
     'LineWidth', 1.5);

grid on;
xlabel('Altitude (m)');
ylabel('Projected Pixel Area');
title('MOB Head Pixel Area vs. Altitude');

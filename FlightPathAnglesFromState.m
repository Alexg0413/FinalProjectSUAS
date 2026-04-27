function [flight_angles] = FlightPathAnglesFromState(aircraft_state)
%Created by: Alessandro Gomez Valdez
%Created: 02/18/2026
%Inputs: Aircraft state
%Outputs: Ground speed, course angle, and flight path angle

u = aircraft_state(7);
v = aircraft_state(8);
w = aircraft_state(9);

uvw = aircraft_state(7:9);

% ground speed
V_g = sqrt(u^2 + v^2 + w^2);

% inertial velocity vector
V_EE = RotationMatrix321(aircraft_state(4:6))' * uvw;

% flight path angle
flight_path = asin(-V_EE(3)/V_g);

% course angle
course_angle = atan2(V_EE(2), V_EE(1));

flight_angles = [V_g; course_angle; flight_path];

end

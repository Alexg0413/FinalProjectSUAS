function control_objectives = PNGuidance(t, aircraft_state, target_state)

pn  = aircraft_state(1);
pe  = aircraft_state(2);
psi = aircraft_state(6);           % yaw ≈ course angle
Va  = norm(aircraft_state(7:9));   % airspeed
vn  = Va * cos(psi);
ve  = Va * sin(psi);

pn_t = target_state(1);
pe_t = target_state(2);
vn_t = target_state(4);
ve_t = target_state(5);

dx = pn_t - pn;
dy = pe_t - pe;
R2 = dx^2 + dy^2 + 1e-6;

dvx = vn_t - vn;
dvy = ve_t - ve;

lambda_dot = (dx*dvy - dy*dvx) / R2;
lambda     = atan2(dy, dx);

R = sqrt(R2);
N_eff = 4;  % standard PN constant 

chi_c      = lambda;                   % steer toward LOS
chi_dot_ff = N_eff * lambda_dot;       % PN anticipatory rate command

control_objectives = [1805; 0; chi_c; chi_dot_ff; 18];
end
function control_objectives = LeadPursuitGuidance(t, aircraft_state, target_state)

% UAV state
pn  = aircraft_state(1);
pe  = aircraft_state(2);
Va  = aircraft_state(6);

% Target state
pn_t = target_state(1);
pe_t = target_state(2);
vn_t = target_state(4);
ve_t = target_state(5);

%position
dx = pn_t - pn;
dy = pe_t - pe;

R = sqrt(dx^2 + dy^2);


% simple estimate 
tau = R / (Va + 1e-6);


tau = min(tau, 10);

%predict the future
pn_future = pn_t + vn_t * tau;
pe_future = pe_t + ve_t * tau;

%aim
dx_f = pn_future - pn;
dy_f = pe_future - pe;

chi_c = atan2(dy_f, dx_f);
chi_c = wrapToPi(chi_c);


control_objectives = [0; 0; chi_c; 0; Va];

end
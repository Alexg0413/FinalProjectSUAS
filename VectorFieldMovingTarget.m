function control_objectives = VectorFieldMovingTarget(t, aircraft_state, target_state)

% UAV position
pn = aircraft_state(1);
pe = aircraft_state(2);

% Target position + velocity
pn_t = target_state(1);
pe_t = target_state(2);
vn_t = target_state(4);
ve_t = target_state(5);


q = [vn_t; ve_t];
q = q / norm(q);   % direction of motion

p0 = [pn_t; pe_t]; % line passes through target

% Cross-track error
e = [-q(2) q(1)] * ([pn; pe] - p0);

% Vector field gain
k = 0.01;

% Desired heading
chi_q = atan2(q(2), q(1));

chi_c = chi_q - atan(k * e);
chi_c = wrapToPi(chi_c);

% Commands
h_c       = 1805;
h_dot_c   = 0;
chi_dot_ff = 0;
Va_c      = 18;

control_objectives = [h_c; h_dot_c; chi_c; chi_dot_ff; Va_c];

end
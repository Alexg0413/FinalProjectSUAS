function control_objectives = PurePursuitGuidance(t, aircraft_state, target_state)

% UAV position
pn = aircraft_state(1);
pe = aircraft_state(2);

% Target position
pn_t = target_state(1);
pe_t = target_state(2);

% Relative position
dx = pn_t - pn;
dy = pe_t - pe;

%Heading
persistent chi_c_prev

chi_raw = atan2(dy, dx);

if isempty(chi_c_prev)
    chi_c_prev = chi_raw;
end

alpha = 0.01;   % smaller to be smoother

chi_c = chi_c_prev + alpha * wrapToPi(chi_raw - chi_c_prev);

chi_c_prev = chi_c;

%commands
h_c       = 1805;   
h_dot_c   = 0;

chi_dot_ff = 0.02;  % small feedforward

Va_c      = 18;

%output
control_objectives = [h_c; h_dot_c; chi_c; chi_dot_ff; Va_c];

end
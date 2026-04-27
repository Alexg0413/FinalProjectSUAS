function control_objectives = LeadPursuitGuidance(t, aircraft_state, target_state)

% UAV position
pn = aircraft_state(1);
pe = aircraft_state(2);

% Target position + velocity
pn_t = target_state(1);
pe_t = target_state(2);
vn_t = target_state(4);
ve_t = target_state(5);

%Prediction time 
tau = 5;  

% Predict future position
pn_future = pn_t + vn_t * tau;
pe_future = pe_t + ve_t * tau;

% Direction to predicted point
dx = pn_future - pn;
dy = pe_future - pe;

chi_raw = atan2(dy, dx);

%smooth
persistent chi_c_prev

if isempty(chi_c_prev)
    chi_c_prev = chi_raw;
end

alpha = 0.05;

chi_c = chi_c_prev + alpha * wrapToPi(chi_raw - chi_c_prev);
chi_c_prev = chi_c;

% Commands
h_c       = 1805;
h_dot_c   = 0;
chi_dot_ff = 0.02;
Va_c      = 18;

control_objectives = [h_c; h_dot_c; chi_c; chi_dot_ff; Va_c];

end
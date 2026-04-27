function control_objectives = VectorFieldPointGuidance(t, aircraft_state, target_state)

pn = aircraft_state(1);
pe = aircraft_state(2);

pn_t = target_state(1);
pe_t = target_state(2);

dx = pn_t - pn;
dy = pe_t - pe;

R = sqrt(dx^2 + dy^2) + 1e-6;

% LOS angle
chi_LOS = atan2(dy, dx);

% field
k = 2;   


chi_c = chi_LOS + atan(-k * (0));  
% we keep this simple for point target

chi_c = wrapToPi(chi_c);

%slow down near target to increase intercept rate
if R < 50
    Va_c = 8;
else
    Va_c = 18;
end

control_objectives = [0; 0; chi_c; 0; Va_c];

end
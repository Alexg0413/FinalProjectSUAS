function target_state = CircularTarget(t)

R = 300;
omega = 0.02;

pn_t = 1000 + R*cos(omega*t);
pe_t = 1000 + R*sin(omega*t);
h_t  = -1805;

vn = -R*omega*sin(omega*t);
ve =  R*omega*cos(omega*t);

target_state = [pn_t; pe_t; h_t; vn; ve];

end
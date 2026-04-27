function target_state = MovingTarget(t)

% Initial Popition
pn0 = 1000;
pe0 = 1000;
h_t = -1805;

% Where does it go 
speed = 10;
angle = pi/6;   % direction of motion

vn = speed * cos(angle);
ve = speed * sin(angle);

% Position update
pn_t = pn0 + vn * t;
pe_t = pe0 + ve * t;

target_state = [pn_t; pe_t; h_t; vn; ve];

end
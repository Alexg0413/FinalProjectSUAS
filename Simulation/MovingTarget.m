function target_state = MovingTarget(t)

% Initial position
pn0 = 1000;
pe0 = 1000;
h_t = -1805;

% velocity
speed = 10;
angle = pi/6;  

vn = speed * cos(angle);
ve = speed * sin(angle);

% Position
pn_t = pn0 + vn * t;
pe_t = pe0 + ve * t;

target_state = [pn_t; pe_t; h_t; vn; ve];

end
function dxdt = spring_est(t, x, u, m, c)
    pos = x(1);
    vel = x(2);
    k = x(3);

    dpos = vel + u(1);
    dvel = (1/m) * (-c*vel + -k*pos) + u(2); 
    dk = 0 + u(3);

    dxdt = [dpos; dvel; dk];
end
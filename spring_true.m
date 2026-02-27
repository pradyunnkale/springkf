function dxdt = spring_true(t, x, m, c, k)
    pos = x(1);
    vel = x(2);

    dpos = vel;
    dvel = (1/m) * (-c*vel + -k*pos); 

    dxdt = [dpos; dvel];
end
function xn1 = rk4(func, xn, un, dt)
    k1 = func(xn, un);
    k2 = func(xn + k1*dt/2, un);
    k3 = func(xn + k2*dt/2, un);
    k4 = func(xn + k3*dt, un);
    xn1 = xn + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
end
function y = dphiz_x1(z)
elp = 0.01;
if abs(z) <= elp
    t0 = z;
    t1 = (pi*abs(t0))/(2*elp);
    y = (pi*cos(t1)*sign(t0))/(t0*2*elp)-sin(t1)/(t0*t0);
else
    y=-1/(z*z);
end
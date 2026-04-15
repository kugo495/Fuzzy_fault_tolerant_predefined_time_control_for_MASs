function y = dphiz_yd(z)
elp = 0.01;
if abs(z) <= elp
    t0 = z;
    t1 = (pi*abs(t0))/(2*elp);
    y = sin(t1)/(t0*t0)-(pi*cos(t1)*sign(t0))/(t0*2*elp);
else
    y=1/(z*z);
end
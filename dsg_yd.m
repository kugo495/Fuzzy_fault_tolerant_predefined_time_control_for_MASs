function y = dsg_yd(z,t)
elp = exp(-0.001*t);
t0 = z*z;
t1 = t0+elp*elp;
t2 = 1/2;
y = -t1^(-t2)+t0*(t1^(-(1+t2)));
end
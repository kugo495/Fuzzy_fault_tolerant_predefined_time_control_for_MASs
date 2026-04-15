function y = sg(z,t)
elp = exp(-0.001*t);
tep = z*z+elp*elp;
y = z/(sqrt(tep));
end
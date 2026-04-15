function y = phiz(z)
elp = 0.01;
if abs(z) <= elp
    y = sin(pi*abs(z)/(2*elp));
else
    y=1/z;
end
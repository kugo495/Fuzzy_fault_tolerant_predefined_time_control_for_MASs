function xi = PTfcn(t)
Tc = 0.8; theta = 0.1; delp = 1;
if t < Tc
    xi = exp(theta*(Tc-t))-1;
else
    xi = delp-delp*tanh(theta*(t-Tc));
end
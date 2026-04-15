function xi = DPTfcn(t)
Tc = 0.8; theta = 0.1; delp = 1;
if t < Tc
    xi = -theta*exp(theta*(Tc-t));
else
    temp = tanh(theta*(t-Tc));
    xi = -theta*delp*(1-temp^2);
end
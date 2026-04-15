function [sys,x0,str,ts,simStateCompliance] = theta12_hat(t,x,u,flag)

switch flag,

  case 0,
    [sys,x0,str,ts,simStateCompliance]=mdlInitializeSizes;

  case 1,
    sys=mdlDerivatives(t,x,u);

  case 2,
    sys=mdlUpdate(t,x,u);

  case 3,
    sys=mdlOutputs(t,x,u);

  case 4,
    sys=mdlGetTimeOfNextVarHit(t,x,u);

  case 9,
    sys=mdlTerminate(t,x,u);

  otherwise
    DAStudio.error('Simulink:blocks:unhandledFlag', num2str(flag));

end

function [sys,x0,str,ts,simStateCompliance]=mdlInitializeSizes
sizes = simsizes;

sizes.NumContStates  = 1;
sizes.NumDiscStates  = 0;
sizes.NumOutputs     = 1;
sizes.NumInputs      = 12;
sizes.DirFeedthrough = 0;
sizes.NumSampleTimes = 1;   % at least one sample time is needed

sys = simsizes(sizes);

x0  = 0.1;

str = [];

ts  = [0 0];

simStateCompliance = 'UnknownSimState';

function sys=mdlDerivatives(t,x,u)
x1 = u(1); x2 = u(2); xd = u(3); dxd = u(4); ddxd = u(5); c1= u(6); c2 = u(7); a2 = u(8); T = u(9); r2 = u(10); w1_bar_hat = u(11); alph1 = u(12);
n = 2;
e2 = x2 - alph1;

TAU1 = (n^(c1/(2*c2)))*pi*c2/(c1*T);
TAU3 = pi*c2/(c1*T);


%% X2 = [x1, x2, w1_bar_hat, w2_bar_hat, xd, dxd, ddxd]
temp2_1 = muA1_fcn(x1)*muA1_fcn(x2)*muA1_fcn(w1_bar_hat)*muA1_fcn(x)*muA1_fcn(xd)*muA1_fcn(dxd)*muA1_fcn(ddxd);
temp2_2 = muA2_fcn(x1)*muA2_fcn(x2)*muA2_fcn(w1_bar_hat)*muA2_fcn(x)*muA2_fcn(xd)*muA2_fcn(dxd)*muA2_fcn(ddxd);
temp2_3 = muA3_fcn(x1)*muA3_fcn(x2)*muA3_fcn(w1_bar_hat)*muA3_fcn(x)*muA3_fcn(xd)*muA3_fcn(dxd)*muA3_fcn(ddxd);
temp2_4 = muA4_fcn(x1)*muA4_fcn(x2)*muA4_fcn(w1_bar_hat)*muA4_fcn(x)*muA4_fcn(xd)*muA4_fcn(dxd)*muA4_fcn(ddxd);
temp2_5 = muA5_fcn(x1)*muA5_fcn(x2)*muA5_fcn(w1_bar_hat)*muA5_fcn(x)*muA5_fcn(xd)*muA5_fcn(dxd)*muA5_fcn(ddxd);
temp2_6 = muA6_fcn(x1)*muA6_fcn(x2)*muA6_fcn(w1_bar_hat)*muA6_fcn(x)*muA6_fcn(xd)*muA6_fcn(dxd)*muA6_fcn(ddxd);
temp2_7 = muA7_fcn(x1)*muA7_fcn(x2)*muA7_fcn(w1_bar_hat)*muA7_fcn(x)*muA7_fcn(xd)*muA7_fcn(dxd)*muA7_fcn(ddxd);
 
temp2 = temp2_1+temp2_2+temp2_3+temp2_4+temp2_5+temp2_6+temp2_7;
phi2 = [temp2_1/temp2, temp2_2/temp2, temp2_3/temp2, temp2_4/temp2, temp2_5/temp2, temp2_6/temp2, temp2_7/temp2]';

sys = (r2/(2*a2*a2))*e2*e2*((phi2')*phi2)-TAU1*(abs(x)^(1+c1/c2)*sign(x))-TAU3*x;

function sys=mdlUpdate(t,x,u)

sys = [];

function sys=mdlOutputs(t,x,u)
sys = x;

function sys=mdlGetTimeOfNextVarHit(t,x,u)
sys=[];

function sys=mdlTerminate(t,x,u)
sys = [];


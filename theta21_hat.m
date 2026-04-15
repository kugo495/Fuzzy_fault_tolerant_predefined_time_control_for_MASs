function [sys,x0,str,ts,simStateCompliance] = theta21_hat(t,x,u,flag)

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
sizes.NumInputs      = 8;
sizes.DirFeedthrough = 0;
sizes.NumSampleTimes = 1;   % at least one sample time is needed

sys = simsizes(sizes);

x0  = 0.1;

str = [];

ts  = [0 0];

simStateCompliance = 'UnknownSimState';

function sys=mdlDerivatives(t,x,u)
x1 = u(1); xd = u(2); dxd = u(3); c1= u(4); c2 = u(5); a1 = u(6); T = u(7); r1 = u(8);

e1 = x1 - xd; n = 2;
TAU1 = (n^(c1/(2*c2)))*pi*c2/(c1*T);
TAU3 = pi*c2/(c1*T);


%% X1 = [x1, w1_bar_hat, xd, dxd]
temp1_1 = muA1_fcn(x1)*muA1_fcn(x)*muA1_fcn(xd)*muA1_fcn(dxd);
temp1_2 = muA2_fcn(x1)*muA2_fcn(x)*muA2_fcn(xd)*muA2_fcn(dxd);
temp1_3 = muA3_fcn(x1)*muA3_fcn(x)*muA3_fcn(xd)*muA3_fcn(dxd);
temp1_4 = muA4_fcn(x1)*muA4_fcn(x)*muA4_fcn(xd)*muA4_fcn(dxd);
temp1_5 = muA5_fcn(x1)*muA5_fcn(x)*muA5_fcn(xd)*muA5_fcn(dxd);
temp1_6 = muA6_fcn(x1)*muA6_fcn(x)*muA6_fcn(xd)*muA6_fcn(dxd);
temp1_7 = muA7_fcn(x1)*muA7_fcn(x)*muA7_fcn(xd)*muA7_fcn(dxd);

temp1 = temp1_1+temp1_2+temp1_3+temp1_4+temp1_5+temp1_6+temp1_7;
phi1 = [temp1_1/temp1, temp1_2/temp1, temp1_3/temp1, temp1_4/temp1, temp1_5/temp1, temp1_6/temp1, temp1_7/temp1]';


sys = (r1/(2*a1*a1))*e1*e1*((phi1')*phi1)-TAU1*((abs(x)^((c2+c1)/c2))*sign(x))-TAU3*x;

function sys=mdlUpdate(t,x,u)

sys = [];

function sys=mdlOutputs(t,x,u)
sys = x;

function sys=mdlGetTimeOfNextVarHit(t,x,u)
sys=[];

function sys=mdlTerminate(t,x,u)
sys = [];


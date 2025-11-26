format long

% sampling time
T = 0.440;

K_2 = 2.54 / 41.7;
K_3 = -4.25;

poles_count = 70;
p_rad = 0.5;
p_center = 0.2;
step_size = 0.15;

% does the plant have a double integrator?
double_integrator_flag = 1;

% should the controller have an integrator?
controller_integrator_flag = 0;

%% Plant Poles and Coefficients in its Partial Fraction Decomposition. Mathematically Derived cs PFD'd plant using trapazoidal on (K_2*K_3)/(s^2)

c_double_integrator = K_2*K_3*T^2;
cs = [c_double_integrator/2 c_double_integrator];
qs = [1];

n = length(qs);
nhat = 0; % length(stablePlantPoles);
nreal = 0; % length(stableRealPlantPoles);
ncomplex = 0; % length(stableComplexPlantPoles);

%% Poles Chosen in the Simple Pole Approximation of W[z]


% sampling time of 500ms, works kinda good
% realWPoles = [-0.639327083097564	0.322359962682729	-0.334958589497457	0.789002552911913	-0.756052707075513	0.967067498994262	0.0791645560950998	0.409696490259070	0.988993407793455	-0.420058297266028	-0.169245372991645	-0.0696169155822282];
% sampling time of 880ms (same for some reason)
% realWPoles = [-0.639327083097564	0.322359962682729	-0.334958589497457	0.789002552911913	-0.756052707075513	0.967067498994262	0.0791645560950998	0.409696490259070	0.988993407793455	-0.420058297266028	-0.169245372991645	-0.0696169155822282]
% sampling time of 880ms test 2
% realWPoles = [];
% sampling time of 880ms test 3
% realWPoles = [0.694215850687339	-0.703836724241946	-0.256438130545056	0.242335037500877	0.985152766814113	0.0343413838264715	0.971212205997625	-0.541461764139440	-0.201949730887976	0.389206005233047	-0.862011296282025	0.490369933109160];
% sampling time of 440ms test 1
% realWPoles = [-0.129341771227482,0.371443290634852,-0.540834731090200,0.948427137842707,0.941828459516742,-0.416762673861306,-0.319902027166411, 0.982960436775704];
% samplign time of 1 s
% realWPoles = [0.694215850687339	-0.703836724241946	-0.256438130545056	0.242335037500877	0.985152766814113	0.0343413838264715	0.971212205997625	-0.541461764139440	-0.201949730887976	0.389206005233047	-0.862011296282025	0.490369933109160];
% sampling time of 880 ms no objective
% realWPoles = [0.923614534080331 + 0.00000000000000i	0.606459341098150 + 0.00000000000000i	-0.550067898635225 + 0.00000000000000i	0.989550782935617 + 0.00000000000000i	-0.863797379020582 + 0.00000000000000i	-0.147543426188767 + 0.00000000000000i	-0.189410458862421 + 0.00000000000000i	-0.197420089910462 + 0.00000000000000i];
realWPoles = [];



% realWPoles = [-0.99 -0.95 0.9 0.99];
% complexWPoles = [
%     0.01+0.01i 0.01-0.01i ... 
%     -0.01+0.01i -0.01-0.01i];

% complexWPoles = generate_poles(poles_count, p_rad, p_center);


% complexWPoles = [0.923614534080331 + 0.00000000000000i	0.606459341098150 + 0.00000000000000i	-0.550067898635225 + 0.00000000000000i	0.989550782935617 + 0.00000000000000i	-0.863797379020582 + 0.00000000000000i	-0.147543426188767 + 0.00000000000000i	-0.189410458862421 + 0.00000000000000i	-0.197420089910462 + 0.00000000000000i	-0.768393165066330 + 0.127293231971290i	-0.768393165066330 - 0.127293231971290i	0.224820847678925 + 0.296418385726663i	0.224820847678925 - 0.296418385726663i];

% complexWPoles = [-0.477575512834951 + 0.00000000000000i	-0.426335690785917 + 0.00000000000000i	0.627508213529176 + 0.00000000000000i	0.180859051900363 + 0.00000000000000i	-0.210145313040850 + 0.00000000000000i	-0.770399188103626 + 0.00000000000000i	0.983044625901704 + 0.00159008163025918i	0.983044625901704 - 0.00159008163025918i	-0.491985314638158 + 0.201106071971106i	-0.491985314638158 - 0.201106071971106i	0.239955989801840 + 0.126595432276564i	0.239955989801840 - 0.126595432276564i];

% % sampling time 500ms and 800ms test 1
% complexWPoles = [];
% sampling time 800ms test 2 (does not work)
% complexWPoles = [0.985280040723475 + 0.00000000000000i	0.0217961454071716 + 0.00000000000000i	0.739554108352729 + 0.00000000000000i	-0.850961484773653 + 0.00000000000000i	0.965326698919433 + 0.00000000000000i	0.836972590502479 + 0.00000000000000i	0.127236620807560 + 0.129438616102303i	0.127236620807560 - 0.129438616102303i	-0.321067760792146 + 0.216217028354175i	-0.321067760792146 - 0.216217028354175i	-0.962961978006596 + 0.112218057832747i	-0.962961978006596 - 0.112218057832747i];
% sampling time test 3
% complexWPoles = [];
% sampling time 440ms
% complexWPoles = [  0.572161643351329 + 0.238476464390675i, 0.572161643351329 - 0.238476464390675i, 0.262090369982130 + 0.243435235672889i, 0.262090369982130 - 0.243435235672889i];
% complex time 1s
% complexWPoles = [0.127236620807560 + 0.129438616102303i	0.127236620807560 - 0.129438616102303i	-0.321067760792146 + 0.216217028354175i	-0.321067760792146 - 0.216217028354175i	-0.962961978006596 + 0.112218057832747i	-0.962961978006596 - 0.112218057832747i];
% complexWPoles = [];
% complex poles 880 ms no objective
 % complexWPoles = [-0.768393165066330 + 0.127293231971290i	-0.768393165066330 - 0.127293231971290i	0.224820847678925 + 0.296418385726663i	0.224820847678925 - 0.296418385726663i];
% complexWPoles = [-0.370198269292886 - 0.157965950168230i	...
%     -0.370198269292886 + 0.157965950168230i	0.168684759945036 - 0.543640921714219i	...
%     0.168684759945036 + 0.543640921714219i	0.689998885856218 - 0.0995064697252267i	...
%     0.689998885856218 + 0.0995064697252267i	0.556997164978021 + 0.281166205320343i	...
%     0.556997164978021 - 0.281166205320343i	-0.0653481085118428 + 0.497624434111463i	...
%     -0.0653481085118428 - 0.497624434111463i];
% complexWPoles = [0.388936335326751 + 0.055931848832448i,0.388936335326751 - 0.055931848832448i,0.345189107078707 + 0.170336950556951i,0.345189107078707 - 0.170336950556951i,0.401262898575624 + 0.191002193186081i,0.401262898575624 - 0.191002193186081i,0.414192093024792 - 0.094886817228576i,0.414192093024792 + 0.094886817228576i,0.472745980279450 - 0.104456650385212i,0.472745980279450 + 0.104456650385212i]
complexWPoles = [0.488936335326751 + 0.055931848832448i,0.488936335326751 - 0.055931848832448i,0.501262898575624 + 0.191002193186081i,0.501262898575624 - 0.191002193186081i,0.445189107078707 + 0.170336950556951i,0.445189107078707 - 0.170336950556951i,0.673270966658333 - 0.120492964497542i,0.673270966658333 + 0.120492964497542i,0.668813631585566 + 0.145985932123684i,0.668813631585566 - 0.145985932123684i];

ps = [realWPoles complexWPoles];

mreal = length(realWPoles);
mcomplex = length(complexWPoles);
m = length(ps);

%% Calculation of alpha, beta, gamma, and gamma hat

alpha = zeros(m);

for i=1:m
    for k=1:n
        alpha(i,i) = alpha(i,i) + cs(k)/(ps(i)-qs(k));
    end
    if double_integrator_flag
        alpha(i,i) = alpha(i,i) + cs(n+1)/((ps(i)-1)^2);
    end
end

beta = zeros(n,m);
if double_integrator_flag
    beta = zeros(n+1,m);
end

for i=1:m
    for k=1:n
        beta(k,i) = cs(k)/(qs(k)-ps(i));
    end
    if double_integrator_flag
        beta(n,i) = beta(n,i) - cs(n+1)/((1-ps(i))^2);
        beta(n+1,i) = cs(n+1)/(1-ps(i));
    end
end

gamma = zeros(n-nhat,m);
if double_integrator_flag
    gamma = zeros(n+1-nhat,m);
end

for i=1:m
    for j=(nhat+1):n
        gamma(j-nhat,i) = cs(j)/(qs(j)-ps(i));
    end
    if double_integrator_flag
        gamma(n-nhat,i) = gamma(n-nhat,i) - cs(n+1)/((1-ps(i))^2);
        gamma(n+1-nhat,i) = cs(n+1)/(1-ps(i));
    end
end

gammaHat = zeros(n-nhat,nhat);
if double_integrator_flag
    gammaHat = zeros(n+1-nhat,nhat);
end

for k=1:nhat
    for j=(nhat+1):n
        gammaHat(j-nhat,k) = cs(j)/(qs(j)-qs(k));
    end
    if double_integrator_flag
        gammaHat(n-nhat,k) = gammaHat(n-nhat,k) - cs(n+1)/((1-qs(k))^2);
        gammaHat(n+1-nhat,k) = cs(n+1)/(1-qs(k));
    end
end

% verify on a simple example that alpha, beta, gamma, and gammahat are correct!
% alpha
% beta
% gamma
% gammaHat

%% Determination of A and b matrices for IOP equations

A = [alpha eye(m) zeros(m,nhat);
     beta [zeros(nhat,m) eye(nhat);
           zeros(size(beta,1)-nhat,m+nhat)];
     zeros(size(gamma)) gamma gammaHat];

b = [zeros(m+size(beta,1),1);
     -cs((nhat+1):end)'];

%% Determination of step response matrices

% time horizon
K = 300;

step_ry = zeros(K,m+nhat);

for k=1:K
    for i=1:m
        step_ry(k,i) = -(1-ps(i)^k)/(1-ps(i));
    end
    for j=1:nhat
        step_ry(k,m+j) = -(1-qs(j)^k)/(1-qs(j));
    end
end

step_ry = step_ry * step_size;

step_ru = zeros(K,m);

for k=1:K
    for i=1:m
        step_ru(k,i) = (1-ps(i)^k)/(1-ps(i));
    end
end

step_ru = step_ru * step_size;

% verify on a simple example that step_ry and step_ru are correct!
%step_ry
%step_ru

%% Determination of steady state vector

steadyState = zeros(1,m+nhat);
if controller_integrator_flag
    steadyState = zeros(3,m+nhat);
end

for i=1:m
    if ~controller_integrator_flag    
        steadyState(i) = 1/(1-ps(i));
    else
        steadyState(1,i) = 1/(1-ps(i));
        steadyState(2,i) = 1/(1-ps(i))^2;
        steadyState(3,i) = 1/(1-ps(i))^3;
    end
end

for k=1:nhat
    if ~controller_integrator_flag
        steadyState(m+k) = 1/(1-qs(k));
    else
        steadyState(1,m+k) = 1/(1-qs(k));
        steadyState(2,m+k) = 1/(1-qs(k))^2;
        steadyState(3,m+k) = 1/(1-qs(k))^3;
    end
end

% verify on a simple example that steadyState is correct!
%steadyState

%% Defining the variables for the optimization

wreal = sdpvar(mreal,1,'full');
wcomplex = sdpvar(mcomplex/2,1,'full','complex');
w = wreal;
for i=1:(mcomplex/2)
    w = [w;
         wcomplex(i);
         conj(wcomplex(i))];
end

xreal = sdpvar(mreal,1,'full');
xcomplex = sdpvar(mcomplex/2,1,'full','complex');
x = xreal;
for i=1:(mcomplex/2)
    x = [x;
         xcomplex(i);
         conj(xcomplex(i))];
end

xhatreal = sdpvar(nreal,1,'full');
xhatcomplex = sdpvar(ncomplex/2,1,'full','complex');
xhat = xhatreal;
for i=1:(ncomplex/2)
    xhat = [xhat;
            xhatcomplex(i);
            conj(xhatcomplex(i))];
end


%% Defining the objective function and constraints for the optimization

ess = 0;
OS = 0.45;
Ts = 7;

Objective = 0;

% IOP constraint
Constraints = [A*[w;x;xhat] == b];

% input saturation constraint
Constraints = [Constraints,
              max(step_ru*w) <= 0.7,
              min(step_ru*w) >= -0.7];

% steady state constraint
if ~controller_integrator_flag
    Constraints = [Constraints,
                   step_size*steadyState*[x;xhat]+step_size==0];
else
    Constraints = [Constraints,
                   step_size*steadyState*[x;xhat]+[step_size;0;0]==[0;0;0]];
end

% overshoot constraint
Constraints = [Constraints, max(step_ry*[x;xhat]) <= (1+OS)*step_size*(-steadyState(1,:)*[x;xhat])];

% settling time constraint
jhat = Ts/T;
Constraints = [Constraints,
               max(step_ry(jhat:end,:)*[x;xhat]) <= 1.02*step_size*(-steadyState(1,:)*[x;xhat]),
               min(step_ry(jhat:end,:)*[x;xhat]) >= 0.98*step_size*(-steadyState(1,:)*[x;xhat])];

%% Solving the optimization problem

% set some options for YALMIP and solver
options = sdpsettings('verbose',1,'solver','mosek');

% solve the problem
sol = optimize(Constraints,Objective,options);

% obtain the solution
wsol = value(w);
xsol = value(x);
xhatsol = value(xhat);

%% Plotting the solution

figure(1)
plot(T*(1:K),step_ry*[xsol;xhatsol]);
xlabel('Time [s]');
ylabel('y[k]');

figure(2)
plot(T*(1:K),step_ru*wsol);
xlabel('Time [s]');
ylabel('u[k]');

% use log scale for heat map?
log_scale_flag = 1;

% heat map
figure(3)
t = linspace(0,2*pi);
plot(cos(t),sin(t),'k--');
hold on;
if log_scale_flag
    scatter(real(ps),imag(ps),50,log(abs(wsol)),'filled');
    scatter(real(qs(1:nhat)),imag(qs(1:nhat)),50,log(abs(xhatsol)),'filled');
else
    scatter(real(ps),imag(ps),50,abs(wsol),'filled');
    scatter(real(qs(1:nhat)),imag(qs(1:nhat)),50,abs(xhatsol),'filled');
end
hold off;
colormap(jet);
colorbar;

%% Recover the transfer functions

z = tf('z',T);

% calculate W
W = 0;
for i=1:m
    W = W + wsol(i)/(z-ps(i));
end

% calculate X
X = 1;
for i=1:m
    X = X + xsol(i)/(z-ps(i));
end
for k=1:nhat
    X = X + xhatsol(k)/(z-qs(k));
end

% remove the imaginary coefficients in W
[num,den] = tfdata(W);
num{1} = real(num{1});
den{1} = real(den{1});
W = tf(num,den,T);

% remove the imaginary coefficients in X
[num,den] = tfdata(X);
num{1} = real(num{1});
den{1} = real(den{1});
X = tf(num,den,T);

% find the poles and zeros of W and X (if desired)
%zpk(W)
%zero(W)
%pole(W)
%zpk(X)
%zero(X)
%pole(X)

%% Verify design in DT
D_3 = zpk(W / X);
%% Motor plant and controller params
K1 = -1.9429;
tau = 0.0251;
T_motor = 0.0088;

motor_controller_num = [-4.2151192873965612761821830645204, 7.2009690817926119149374861698693, -5.550618273699910997998955196649, 1.85297131508827042466531890856, -0.16070039462327499756796463857961];
motor_controller_den = [1, -1.6802808485534449500775622254878, 1.2606888133677464354891905711286, -0.47624047775781872001351217735701, 0.10685796521892981845334318849441, -0.0090661282820412348098752291977384];
%% Beam params
%
k = D_3.K;
K2 = 2.54 / 41.7;
K3 = -4.25;
T_beam = T;

%% GIVE ME POLES
syms x

% define z and p (uncomment your data)
z = [-0.477818196889390 + 0.654034367398391i
-0.477818196889390 - 0.654034367398391i
0.704017868464163 + 0.492279914061654i
0.704017868464163 - 0.492279914061654i
0.889552085890218 + 0.00000000000000i
0.778225471622903 + 0.150303871269718i
0.778225471622903 - 0.150303871269718i];  

p = [0.177058368403363 + 0.763202053274821i
0.177058368403363 - 0.763202053274821i
-0.207350967012452 + 0.277602335913745i
-0.207350967012452 - 0.277602335913745i
0.679501239574290 + 0.479120167169024i
0.679501239574290 - 0.479120167169024i
0.782196555368365 + 0.151119443259330i
0.782196555368365 - 0.151119443259330i
];


beam_controller_num = k * poly(z);
beam_controller_den = poly(p);

num_temp = vpa(expand(k * prod(x - z)));
den_temp = vpa(expand(prod(x - p)));


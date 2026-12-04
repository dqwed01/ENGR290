%% ENGR 290 - Team 10 
clear; clc; close all;
%% Settings
g = 9.81; rho = 1.204;
s.distance = 2.35; s.lane = 0.50; s.theta = pi/2;
s.tmax = 120; s.entrySpeed = 0.80; s.stopSpeed = 0.05;
s.cornerStart = -0.35; s.headingTime = 10;
s.Kp = 2; s.Kd = 0.7; s.disturbance = 0.008;
s.opts = odeset('RelTol',1e-8,'AbsTol',1e-9,'MaxStep',0.02);
s.wall = [-s.distance,-s.lane/2; s.lane/2,-s.lane/2; ...
    s.lane/2,s.distance; -s.lane/2,s.distance; ...
    -s.lane/2,s.lane/2; -s.distance,s.lane/2];
%% DESIGN INPUTS
D = [0.769 0.00859 0.0197 0 0     0  0.1441 0 0.1039 0.389 0.320 0.389 0.320 0     0.408  6;
     0.760 0.00883 0.0030 0 0.010 0 -0.1150 0 0.0864 0.360 0.240 0.380 0.260 0     0.4604 6;
     0.733 0.00926 0.0163 0 0     0  0.1280 0 0.0980 0.400 0.250 0.430 0.280 0.085 0.476  6];
labels = {'Design 1','Design 2','Design 3'};
damping = repmat([0.08 0.12 0.004],3,1); 
servoMax = [90 90 90];                    
thrustMeasured = [NaN NaN NaN];           
thrustCFM = [108.2 108.2 108.2];
thrustTip = [0.116 0.116 0.116];          
thrustHub = [0.045 0.045 0.045];          
thrustEfficiency = [0.85 0.85 0.85];
liftShutoff = [107.1 107.1 107.1];        
liftFreeCFM = [113.1 113.1 113.1];
Cd = [0.6 0.6 0.6];                      
batteryWh = [NaN NaN NaN];                
usableFraction = [0.8 0.8 0.8];           
batteryPowerW = [NaN NaN NaN];            
reportedRuntime = [20.2 NaN 15.4];        
components = {[],[],[]};
CADoutline = {[],[],[]};
measured = NaN(3,5);
%% Mass, lift and thrust
for k = 1:3
    Q = thrustCFM(k)*0.00047194745;
    Afan = pi/4*(thrustTip(k)^2-thrustHub(k)^2);
    assert(Afan>0);
    Fmodel = thrustEfficiency(k)*rho*Q^2/Afan;
    d = D(k,:);
    p.name = labels{k}; p.M = d(1); p.I = d(2); p.com = d(3:4);
    p.lift = d(5:6); p.pivot = d(7:8); p.A = d(9);
    p.L = d(10); p.W = d(11); p.Nc = d(16);
    if ~isempty(components{k})
        [p.M,p.com,p.I] = massProperties(components{k});
    end
    p.arm = p.pivot-p.com;
    p.F = Fmodel;
    if isfinite(thrustMeasured(k)), p.F = thrustMeasured(k); end
    p.b = damping(k,:); p.deltaMax = deg2rad(servoMax(k));
    assert(p.M>0 && p.I>0 && p.F>0 && p.A>0 && all(p.b>=0));
    assert(abs(p.arm(1))>1e-6 && p.deltaMax>0 && p.deltaMax<=pi/2);
    p.poly = makeOutline(k,d(12),d(13),d(14));
    if ~isempty(CADoutline{k}), p.poly = CADoutline{k}; end
    assert(size(p.poly,2)==2 && size(p.poly,1)>=3);
    p.poly = p.poly-p.com;
    p.perim = sum(hypot(diff([p.poly(:,1);p.poly(1,1)]), ...
                       diff([p.poly(:,2);p.poly(1,2)])));
    p.pNeed = p.M*g/p.A;
    p.margin = 100*(1-p.pNeed/liftShutoff(k));
    p.Qop = liftFreeCFM(k)*0.00047194745*max(0,p.margin/100);
    p.gap = 1000*p.Qop/(Cd(k)*p.perim*sqrt(2*p.pNeed/rho));
    p.runtime = 60*batteryWh(k)*usableFraction(k)/batteryPowerW(k);
    p.maxDim = diameter(p.poly); p.reportedDim = d(15);
    p.spin = 2*max(hypot(p.poly(:,1),p.poly(:,2)));
    p.clearance = min(s.lane/2-max(p.poly(:,2)),s.lane/2+min(p.poly(:,2)));
    P(k) = p;
end
%% Numerical simulations
for k = 1:3
    p = P(k);
    A(k).straight = straight(p,s);
    A(k).turn = turn(p,s,zeros(6,1));
    A(k).corner = turn(p,s,[s.cornerStart;0;0;s.entrySpeed;0;0]);
    A(k).heading = heading(p,s);
    A(k).coast = coast(p,s);
    A(k).wallClear = wallClearance(A(k).corner,p,s);
    A(k).drift = max(abs(A(k).corner.z(:,5)));
    A(k).settle = settling(A(k).heading,deg2rad(2),deg2rad(5));
    A(k).coastDistance = hypot(A(k).coast.z(end,1),A(k).coast.z(end,2));
    if ~A(k).coast.ok, A(k).coastDistance = NaN; end
    A(k).straightExact = straightExact(p,s); 
    A(k).coastExact = NaN;
    if p.b(1)>0, A(k).coastExact = p.M/p.b(1)*(s.entrySpeed-s.stopSpeed); end
end
%% Sensitivity
factors = [1 1 1; .9 1 1; 1.1 1 1; 1 .8 1; 1 1.2 1; 1 1 .5; 1 1 1.5];
cases = {'Base','Mass -10%','Mass +10%','Thrust -20%','Thrust +20%','Drag -50%','Drag +50%'};
for k = 1:3
    for j = 1:size(factors,1)
        p = P(k); p.M = p.M*factors(j,1); p.I = p.I*factors(j,1);
        p.F = p.F*factors(j,2); p.b = p.b*factors(j,3);
        q = straight(p,s); w = turn(p,s,zeros(6,1));
        sensitivityStraight(j,k) = q.time; sensitivityTurn(j,k) = w.time;
    end
end
%% Results and validation
for k = 1:3
    p = P(k); a = A(k);
    rows(k,:) = [p.M,1000*norm(p.com-p.lift),p.I,p.F,p.pNeed,p.margin,p.gap, ...
        1000*p.maxDim,1000*p.clearance,a.straight.time,a.turn.time, ...
        a.drift,1000*a.wallClear,a.settle,a.coastDistance,p.runtime,p.Nc, ...
        1000*p.reportedDim,1000*p.spin];
    checks(k,:) = [a.straightExact,a.straight.time, ...
        100*abs(a.straight.time-a.straightExact)/a.straightExact, ...
        a.coastExact,a.coastDistance,100*abs(a.coastDistance-a.coastExact)/a.coastExact, ...
        rad2deg(a.turn.z(end,3)),a.turn.z(end,6)];
    fprintf('%s: yaw rest-to-rest = %.3f s; residual speed = %.3f m/s\n', ...
        p.name,a.turn.time,norm(a.turn.z(end,4:5)));
end
names = {'Mass_kg','COM_offset_mm','Izz_kgm2','Thrust_N','Pressure_Pa', ...
    'Reserve_pct','Gap_est_mm','Outline_diameter_mm','Side_clearance_mm', ...
    'Straight_s','Turn_s','Peak_sway_ms','Corner_clearance_mm','Heading_settle_s', ...
    'Coast_m','Runtime_min','Nc','PDR_dimension_mm','COM_spin_diameter_mm'};
Results = array2table(rows,'VariableNames',names,'RowNames',labels);
Validation = array2table(checks,'VariableNames',{'Straight_exact_s','Straight_ODE_s', ...
    'Straight_error_pct','Coast_exact_m','Coast_ODE_m','Coast_error_pct','Final_yaw_deg','Final_yaw_rate'}, ...
    'RowNames',labels);
Predicted = rows(:,[10 11 15 7 16]);
ErrorPercent = 100*abs(Predicted-measured)./abs(measured);
ErrorPercent(measured==0) = NaN;
TestError = array2table(ErrorPercent,'RowNames',labels,'VariableNames', ...
    {'Straight_pct','Turn_pct','Coast_pct','Gap_pct','Runtime_pct'});
Targets = [0.750 20 25 3 480 100 3.5 1.4 10 6];
values = rows(:,[1 2 6 7 8 9 10 11 16 17]);
less = [true true false false true false true true false true];
status = strings(3,numel(Targets));
for k = 1:3
    for j = 1:numel(Targets)
        if ~isfinite(values(k,j)), status(k,j) = "UNKNOWN";
        elseif (less(j) && values(k,j)<=Targets(j)) || (~less(j) && values(k,j)>=Targets(j))
            status(k,j) = "MEETS";
        else, status(k,j) = "MISSES"; end
        if j==5 && isempty(CADoutline{k}), status(k,j) = "PROXY ONLY"; end
    end
end
Screening = array2table(status,'RowNames',labels,'VariableNames', ...
    {'S2_Mass','S5_COM','S3_Pressure','S4_Gap','S1_Size','S8_Clearance', ...
    'S6_Straight','S7_Turn','S12_Runtime','S9_Count'});
disp(Results); disp(Validation); disp(Screening); disp(TestError);
fprintf('Screening is predictive only; outline and damping assumptions require tests.\n');
fprintf('Design 1 footprint is a deck ellipse proxy, not an inflated skirt.\n');
fprintf('Reported PDR runtime [min]: '); fprintf('%.2f ',reportedRuntime); fprintf('\n');
%% Figures
C = lines(3);
figure('Name','FDR motion comparison','Color','w');
for k = 1:3
    a = A(k);
    subplot(2,2,1); hold on; plot(a.straight.t,a.straight.z(:,1),'Color',C(k,:),'LineWidth',1.5);
    subplot(2,2,2); hold on; plot(a.straight.t,a.straight.z(:,4),'Color',C(k,:),'LineWidth',1.5);
    subplot(2,2,3); hold on; plot(a.turn.t,rad2deg(a.turn.z(:,3)),'Color',C(k,:),'LineWidth',1.5);
    subplot(2,2,4); hold on; plot(a.turn.t,a.turn.z(:,6),'Color',C(k,:),'LineWidth',1.5);
end
yl = {'X [m]','u [m/s]','Yaw [deg]','Yaw rate [rad/s]'};
tl = {'Straight displacement','Surge velocity','90 degree yaw','Yaw rate'};
for j = 1:4, subplot(2,2,j); grid on; xlabel('Time [s]'); ylabel(yl{j}); title(tl{j}); legend(labels,'Location','best'); end
figure('Name','Corner trajectories','Color','w');
for k = 1:3
    subplot(1,3,k); hold on; axis equal; grid on;
    w = [s.wall;s.wall(1,:)]; plot(w(:,1),w(:,2),'k','LineWidth',1.4);
    a = A(k).corner; plot(a.z(:,1),a.z(:,2),'Color',C(k,:),'LineWidth',1.7);
    tdraw = unique([0:0.2:a.t(end),a.t(end)]);
    states = interp1(a.t,a.z,tdraw);
    for j = 1:size(states,1)
        v = worldOutline(P(k),states(j,:)); v = [v;v(1,:)];
        plot(v(:,1),v(:,2),'Color',C(k,:));
    end
    title(sprintf('%s: %.0f mm',labels{k},1000*A(k).wallClear));
    xlabel('X [m]'); ylabel('Y [m]');
end
figure('Name','Heading and coast-down','Color','w');
for k = 1:3
    a = A(k);
    subplot(2,2,1); hold on; plot(a.heading.t,rad2deg(a.heading.z(:,3)),'Color',C(k,:));
    subplot(2,2,2); hold on; plot(a.heading.t,a.heading.z(:,6),'Color',C(k,:));
    subplot(2,2,3); hold on; plot(a.coast.t,a.coast.z(:,1),'Color',C(k,:));
    subplot(2,2,4); hold on; plot(a.coast.t,hypot(a.coast.z(:,4),a.coast.z(:,5)),'Color',C(k,:));
end
yl = {'Heading error [deg]','Yaw rate [rad/s]','Coast distance [m]','Speed [m/s]'};
for j = 1:4, subplot(2,2,j); grid on; xlabel('Time [s]'); ylabel(yl{j}); legend(labels,'Location','best'); end
figure('Name','Sensitivity analysis','Color','w');
subplot(2,1,1); bar(sensitivityStraight); ylabel('Straight time [s]'); grid on; legend(labels); set(gca,'XTick',1:7,'XTickLabel',cases); xtickangle(20);
subplot(2,1,2); bar(sensitivityTurn); ylabel('Turn time [s]'); grid on; legend(labels); set(gca,'XTick',1:7,'XTickLabel',cases); xtickangle(20);
figure('Name','Mass and lift geometry','Color','w');
for k = 1:3
    subplot(1,3,k); hold on; axis equal; grid on;
    p = P(k); v = [p.poly;p.poly(1,:)]+p.com;
    plot(v(:,1)*1000,v(:,2)*1000,'k');
    plot(p.com(1)*1000,p.com(2)*1000,'ro','MarkerFaceColor','r');
    plot(p.lift(1)*1000,p.lift(2)*1000,'bs');
    plot(p.pivot(1)*1000,p.pivot(2)*1000,'kd');
    title(labels{k}); xlabel('Deck x [mm]'); ylabel('Deck y [mm]');
    legend('Outline','COM','Lift centre','Thrust pivot','Location','best');
end
%% Export
out = 'FDR_results'; if ~exist(out,'dir'), mkdir(out); end
writetable(Results,fullfile(out,'design_comparison.csv'),'WriteRowNames',true);
writetable(Validation,fullfile(out,'model_validation.csv'),'WriteRowNames',true);
writetable(Screening,fullfile(out,'spec_screening.csv'),'WriteRowNames',true);
writetable(TestError,fullfile(out,'test_error.csv'),'WriteRowNames',true);
writetable(array2table([sensitivityStraight sensitivityTurn],'RowNames',cases, ...
    'VariableNames',{'Straight_D1','Straight_D2','Straight_D3','Turn_D1','Turn_D2','Turn_D3'}), ...
    fullfile(out,'sensitivity.csv'),'WriteRowNames',true);
fig = findall(groot,'Type','figure');
for k = 1:numel(fig), saveas(fig(k),fullfile(out,[get(fig(k),'Name') '.png'])); end
save(fullfile(out,'simulation_data.mat'),'P','A','Results','Validation','Screening','sensitivityStraight','sensitivityTurn','s');
%% Local functions
function dz = model(z,p,F,delta,Td)
    psi=z(3); u=z(4); v=z(5); r=z(6);
    tau_u=F*cos(delta); tau_v=F*sin(delta);
    tau_r=p.arm(1)*tau_v-p.arm(2)*tau_u;
    dz=[u*cos(psi)-v*sin(psi); u*sin(psi)+v*cos(psi); r; ...
        (tau_u-p.b(1)*u)/p.M; (tau_v-p.b(2)*v)/p.M; ...
        (tau_r-p.b(3)*r+Td)/p.I];
end
function t = straightExact(p,s)
    m=p.M; b=p.b(1); F=p.F; d=s.distance;
    if b<1e-9, t=sqrt(2*m*d/F); return; end
    x=@(t) F/b*(t+m/b*expm1(-b*t/m))-d;
    if x(s.tmax)<0, t=NaN; else, t=fzero(x,[0 s.tmax]); end
end
function a = straight(p,s)
    opts=odeset(s.opts,'Events',@(t,z) event(z(1)-s.distance,1));
    [t,z,te]=ode45(@(t,z) model(z,p,p.F,0,0),[0 s.tmax],zeros(6,1),opts);
    a=pack(t,z,~isempty(te));
end
function a = turn(p,s,z0)
    d=sign(p.arm(1))*p.deltaMax;
    torque=@(d) p.F*(p.arm(1)*sin(d)-p.arm(2)*cos(d));
    accel=torque(d)/p.I; brake=-torque(-d)/p.I; c=p.b(3)/p.I;
    assert(accel>0 && brake>0,'Steering cannot produce both torque signs.');
    target=z0(3)+s.theta;
    opt1=odeset(s.opts,'Events',@(t,z) event(z(3)+brakeAngle(max(0,z(6)),brake,c)-target,1));
    [t1,z1,e1]=ode45(@(t,z) model(z,p,p.F,d,0),[0 s.tmax],z0,opt1);
    if isempty(e1) || t1(end)>=s.tmax, a=pack(t1,z1,false); return; end
    opt2=odeset(s.opts,'Events',@(t,z) event(z(6),-1));
    [t2,z2,e2]=ode45(@(t,z) model(z,p,p.F,-d,0),[t1(end) s.tmax],z1(end,:).',opt2);
    a=pack([t1;t2(2:end)],[z1;z2(2:end,:)],~isempty(e2));
end
function h = brakeAngle(r,A,c)
    if c<1e-7, h=r^2/(2*A); else, h=(c*r/A-log1p(c*r/A))*A/c^2; end
end
function a = heading(p,s)
    z0=[0;0;deg2rad(15);0;0;0];
    trim=atan2(p.arm(2)*sign(p.arm(1)),abs(p.arm(1)));
    delta=@(z) max(-p.deltaMax,min(p.deltaMax,trim+sign(p.arm(1))*(-s.Kp*z(3)-s.Kd*z(6))));
    [t,z]=ode45(@(t,z) model(z,p,p.F,delta(z),s.disturbance*(t>=0.5 && t<0.7)), ...
        [0 s.headingTime],z0,s.opts);
    a=pack(t,z,true);
end
function a = coast(p,s)
    z0=[0;0;0;s.entrySpeed;0;0];
    opts=odeset(s.opts,'Events',@(t,z) event(hypot(z(4),z(5))-s.stopSpeed,-1));
    [t,z,te]=ode45(@(t,z) model(z,p,0,0,0),[0 s.tmax],z0,opts);
    a=pack(t,z,~isempty(te));
end
function a = pack(t,z,ok)
    a.t=t; a.z=z; a.ok=ok; a.time=NaN;
    if ok, a.time=t(end); end
end
function [value,isterminal,direction] = event(value,direction)
    isterminal=1;
end
function t = settling(a,angleTol,rateTol)
    bad=find(abs(a.z(:,3))>angleTol | abs(a.z(:,6))>rateTol,1,'last');
    if isempty(bad), t=0; elseif bad==numel(a.t), t=NaN; else, t=a.t(bad+1); end
end
function [M,G,I] = massProperties(c)
    m=c(:,1); M=sum(m); G=sum(c(:,2:3).*m,1)/M;
    I=sum(c(:,4)+m.*sum((c(:,2:3)-G).^2,2));
end
function q = makeOutline(k,L,W,R)
    if k==1
        t=(0:179)'*2*pi/180; q=[L/2*cos(t),W/2*sin(t)];
    elseif k==3 && R>0
        assert(R<=min(L,W)/2);
        t=linspace(-pi/2,0,25)'; a=[L/2-R+R*cos(t),-W/2+R+R*sin(t)];
        t=linspace(0,pi/2,25)'; b=[L/2-R+R*cos(t),W/2-R+R*sin(t)];
        q=[-L/2,-W/2;a;b;-L/2,W/2];
    else
        q=[-L/2,-W/2;L/2,-W/2;L/2,W/2;-L/2,W/2];
    end
end
function d = diameter(q)
    d=0;
    for k=1:size(q,1), d=max(d,max(hypot(q(:,1)-q(k,1),q(:,2)-q(k,2)))); end
end
function q = worldOutline(p,z)
    c=cos(z(3)); s=sin(z(3)); q=p.poly*[c s;-s c]+z(1:2);
end
function c = wallClearance(a,p,s)
    c=Inf; w=[s.wall;s.wall(1,:)];
    v=[p.poly;p.poly(1,:)]; dense=[]; % negative means outside the lane.
    for j=1:size(v,1)-1
        f=linspace(0,1,max(2,ceil(norm(v(j+1,:)-v(j,:))/0.005)+1))';
        dense=[dense;v(j,:)+f*(v(j+1,:)-v(j,:))]; 
    end
    p.poly=dense;
    for k=1:size(a.z,1)
        q=worldOutline(p,a.z(k,:)); inside=inpolygon(q(:,1),q(:,2),w(:,1),w(:,2));
        dist=Inf(size(q,1),1);
        for j=1:size(w,1)-1
            e=w(j+1,:)-w(j,:); f=max(0,min(1,((q-w(j,:))*e')/sum(e.^2)));
            d=q-(w(j,:)+f*e); dist=min(dist,hypot(d(:,1),d(:,2)));
        end
        dist(~inside)=-dist(~inside); c=min(c,min(dist));
    end
end

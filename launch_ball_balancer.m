function [out, gains, dashboard] = launch_ball_balancer(gains, scenario)
% BALL BALANCER — student launcher (MATLAB R2024b + Simulink + Simscape Multibody).
% Keep this file beside ball_balancer_simscape.slx. No installation is needed.
% Run:  launch_ball_balancer
% First choose static, circle, or diagonal; then enter gains and initial state.
% The simulation opens a dashboard with shared animation/plot playback controls.
%
% Optional: [out,gains,app] = launch_ball_balancer([0.39 0.098 0.435]);
% Replay:   [~,~,app] = launch_ball_balancer('replay',out);
% Scripted scenarios use SI units and fields Goal, Initial, GoalMode,
% Amplitude and Period; Initial = [x y clearance vx vy vz].
% GoalMode: 1=static, 2=circle, 3=diagonal. Amplitude is radius or per-axis
% half-span. Period is a full cycle in seconds. The fixed step is 0.01 s.
% All supporting runtime functions are included below in this same file.
if nargin>0 && (ischar(gains)||isstring(gains))
 action=char(gains);
 switch action
  case 'setup'
   ball_balancer_student_setup(scenario);out=[];gains=[];dashboard=[];return
  case 'replay'
   out=scenario;gains=out.runScenario.Gains;dashboard=ball_balancer_dashboard(out);return
  otherwise
   error('BallBalancer:Action','Use launch_ball_balancer, or launch_ball_balancer(''replay'',out).');
 end
end
folder=fileparts(mfilename('fullpath'));previous=pwd;cleanup=onCleanup(@()cd(previous));cd(folder);
mdl='ball_balancer_simscape';
assert(isfile(fullfile(folder,[mdl '.slx'])),'BallBalancer:MissingModel', ...
 'Keep ball_balancer_simscape.slx in the same folder as this launcher.');
% Keep automatic backups/cache files out of the two-file student folder.
oldAutosave=get_param(0,'AutoSaveOptions');runAutosave=oldAutosave;runAutosave.SaveOnModelUpdate=false;
autosaveCleanup=onCleanup(@()set_param(0,'AutoSaveOptions',oldAutosave)); %#ok<NASGU>
set_param(0,'AutoSaveOptions',runAutosave);
% Restore all preferences when this run finishes, including cancellation.
% Route generated simulation/cache files away from the student folder.
oldFileGen=Simulink.fileGenControl('getConfig');
cacheCleanup=onCleanup(@()restoreFileGeneration(oldFileGen)); %#ok<NASGU>
Simulink.fileGenControl('set','CacheFolder',fullfile(tempdir,'BallBalancerCache'), ...
 'CodeGenFolder',fullfile(tempdir,'BallBalancerCode'),'createDir',true);
load_system(mdl);set_param(mdl,'InitFcn','launch_ball_balancer(''setup'',bdroot);');ws=get_param(mdl,'ModelWorkspace');
assert(ws.hasVariable('studentGoalMode'),'BallBalancer:ModelVersion','Use the model supplied beside this launcher.');
open_system(mdl);
scope=get_param([mdl '/Live actuator and error graphs/Actuator commands and position error'],'ScopeConfiguration');
oldOpen=scope.OpenAtSimulationStart;scope.OpenAtSimulationStart=false;
scopeCleanup=onCleanup(@()restoreScope(scope,oldOpen)); %#ok<NASGU>
% Interactive runs prompt through the model InitFcn (also used by Run).
if nargin>0
 validateattributes(gains,{'numeric'},{'real','finite','size',[1 3]});
 in=Simulink.SimulationInput(mdl);

else
 in=Simulink.SimulationInput(mdl);
end
in=in.setModelParameter('EnablePacing','off','SimMechanicsOpenEditorOnUpdate','off');
try
 if nargin>1,out=simulate_ball_balancer(gains,in,scenario);elseif nargin>0,out=simulate_ball_balancer(gains,in);else,out=sim(in);end
catch exception
 if contains(getReport(exception),'BallBalancer:Cancelled')||contains(exception.message,'Simulation cancelled;')
  out=[];gains=[];dashboard=[];fprintf('Simulation cancelled.\n');return
 end
 rethrow(exception)
end
if nargin==0
 ws=get_param(mdl,'ModelWorkspace');gains=ws.getVariable('studentGains');
 out.runScenario=struct('Gains',gains,'Goal',ws.getVariable('studentGoal'),'Initial',ws.getVariable('studentInitial'), ...
  'GoalMode',ws.getVariable('studentGoalMode'),'Amplitude',ws.getVariable('studentGoalAmplitude'),'Period',ws.getVariable('studentGoalPeriod'));
end
dashboard=ball_balancer_dashboard(out);
fprintf('Use Play or drag the time slider in the unified dashboard.\n');
end

function restoreScope(scope,value)
scope.OpenAtSimulationStart=value;
end


function restoreFileGeneration(config)
Simulink.fileGenControl('setConfig','config',config);
end


function ball_balancer_student_setup(mdl)
% Select task FIRST; apply all settings atomically after validation.
ws=get_param(mdl,'ModelWorkspace');g=ws.getVariable('studentGains');
goal=ws.getVariable('studentGoal');initial=ws.getVariable('studentInitial');
mode=ws.getVariable('studentGoalMode');amp=ws.getVariable('studentGoalAmplitude');period=ws.getVariable('studentGoalPeriod');
if ws.getVariable('studentPromptEnabled') && ~strcmp(get_param(mdl,'SimulationStatus'),'updating')
 [selection,ok]=listdlg('PromptString','Select the goal for this simulation:', ...
  'SelectionMode','single','ListString',{'1. Static position goal','2. Follow a circle','3. Follow a diagonal'}, ...
  'InitialValue',mode,'ListSize',[320 95],'Name','Choose simulation goal');
 if ~ok,error('BallBalancer:Cancelled','Simulation cancelled; no settings were applied.');end
 mode=selection;
 answer=askNumbers({'Shared Kp (rad/m)','Shared Ki (rad/(m*s))','Shared Kd (rad*s/m)'}, ...
  'Shared X/Y PID gains',g);
 g=reshape(answer,1,3);
 labels={'Goal X (mm, plate centre = 0)','Goal Y (mm, plate centre = 0)', ...
  'Initial ball X (mm)','Initial ball Y (mm)','Initial clearance above plate (mm)', ...
  'Initial X velocity (mm/s)','Initial Y velocity (mm/s)','Initial Z velocity (mm/s, positive up)'};
 if mode~=1,labels{1}='Path centre X (mm)';labels{2}='Path centre Y (mm)';end
 defaults=1000*[goal initial];
 while true
  values=askNumbers(labels,'Target and initial conditions',defaults);
  fitsCentre=all(abs(values(1:2))<=117.5);
  if mode~=1,fitsCentre=all(abs(values(1:2))<117.5);end
  if fitsCentre&&all(abs(values(3:4))<=117.5)&&values(5)>=0&&values(5)<=200
   goal=reshape(values(1:2),1,2)/1000;initial=reshape(values(3:8),1,6)/1000;break
  end
  uiwait(errordlg('Goal and initial X/Y must lie between -117.5 and +117.5 mm. Moving-path centres must be strictly inside these bounds. Initial clearance must be 0 to 200 mm.', ...
   'Check your scenario','modal'));defaults=values;
 end
 if mode~=1
  amp=min(amp,.9*min(.1175-abs(goal)));
  if mode==2,amplitudeLabel='Circle radius (mm)';else,amplitudeLabel='Diagonal half-span per axis (mm)';end
  defaults=[amp*1000 period];
  while true
   values=askNumbers({amplitudeLabel,'Full cycle period (s)'},'Moving goal settings',defaults);
   try
    ball_balancer_validate_goal(mode,goal,values(1)/1000,values(2));
    amp=values(1)/1000;period=values(2);break
   catch ex
    uiwait(errordlg(ex.message,'Check your goal path','modal'));defaults=values;
   end
  end
 end
end
ball_balancer_validate_goal(mode,goal,amp,period);
validateattributes(g,{'numeric'},{'real','finite','size',[1 3]});
validateattributes(goal,{'numeric'},{'real','finite','size',[1 2]});
validateattributes(initial,{'numeric'},{'real','finite','size',[1 6]});
assert(all(abs(goal)<=.1175)&&all(abs(initial(1:2))<=.1175)&&initial(3)>=0&&initial(3)<=.2, ...
 'BallBalancer:Scenario','Goal/initial XY must fit the ball on the plate; clearance must be 0 to 0.2 m.');
assignin(ws,'studentGoalMode',mode);assignin(ws,'studentGoalAmplitude',amp);assignin(ws,'studentGoalPeriod',period);
assignin(ws,'studentGains',g);assignin(ws,'studentGoal',goal);assignin(ws,'studentInitial',initial);
fprintf('\nShared PID [Kp Ki Kd] = [%.5g %.5g %.5g]\nGoal = [%.1f %.1f] mm\n',g,goal*1000);
fprintf('Initial [x y clearance vx vy vz] = [%g %g %g %g %g %g] in SI units\n',initial);
end
function values=askNumbers(labels,title,defaults)
defaults=arrayfun(@(v)sprintf('%.8g',v),defaults,'UniformOutput',false);
while true
 answer=inputdlg(labels,title,[1 58],defaults);
 if isempty(answer),error('BallBalancer:Cancelled','Simulation cancelled; no settings were applied.');end
 values=cellfun(@str2double,answer);
 if isreal(values)&&all(isfinite(values)),return;end
 uiwait(errordlg('Enter one finite real number in every field.','Check your entries','modal'));defaults=answer;
end
end


function ball_balancer_validate_goal(mode,center,amplitude,period)
validateattributes(mode,{'numeric'},{'scalar','integer','>=',1,'<=',3});
validateattributes(center,{'numeric'},{'real','finite','size',[1 2]});
validateattributes(amplitude,{'numeric'},{'real','finite','scalar','nonnegative'});
validateattributes(period,{'numeric'},{'real','finite','scalar','positive'});
margin=0;if mode~=1,margin=amplitude;assert(amplitude>0,'BallBalancer:Scenario','Moving goals require a positive radius or half-span.');end
assert(all(abs(center)+margin<=.1175+1e-12),'BallBalancer:Scenario', ...
 'The entire goal path must fit within +/-117.5 mm. Reduce its radius/half-span or move its centre.');
end


function out = simulate_ball_balancer(gains, in, scenario)
% Explicit, noninteractive run. Scenario.Goal and Scenario.Initial use SI units.
mdl='ball_balancer_simscape';load_system(mdl);
validateattributes(gains,{'numeric'},{'real','finite','size',[1 3]});
if nargin<2||isempty(in),in=Simulink.SimulationInput(mdl);end
ws=get_param(mdl,'ModelWorkspace');
assert(ws.hasVariable('studentGoalMode'),'BallBalancer:ModelVersion','Use the model supplied beside this launcher.');
names={'studentGains','studentPromptEnabled','studentGoal','studentInitial','studentGoalMode','studentGoalAmplitude','studentGoalPeriod'};
old=cellfun(@(n)ws.getVariable(n),names,'UniformOutput',false);
cleanup=onCleanup(@()restoreWorkspace(ws,names,old));
assignin(ws,'studentGains',gains);assignin(ws,'studentPromptEnabled',false);
if nargin>=3
 mode=1;amp=.04;period=20;
 if isfield(scenario,'GoalMode'),mode=scenario.GoalMode;end
 if isfield(scenario,'Amplitude'),amp=scenario.Amplitude;end
 if isfield(scenario,'Period'),period=scenario.Period;end
 assignin(ws,'studentGoalMode',mode);assignin(ws,'studentGoalAmplitude',amp);assignin(ws,'studentGoalPeriod',period);
 assignin(ws,'studentGoal',scenario.Goal);assignin(ws,'studentInitial',scenario.Initial);
end
out=sim(in);
record=struct('Gains',gains,'Goal',ws.getVariable('studentGoal'),'Initial',ws.getVariable('studentInitial'), ...
 'GoalMode',ws.getVariable('studentGoalMode'),'Amplitude',ws.getVariable('studentGoalAmplitude'),'Period',ws.getVariable('studentGoalPeriod'));
out.runScenario=record;
end
function restoreWorkspace(ws,names,values)
for i=1:numel(names),assignin(ws,names{i},values{i});end
end


function app = ball_balancer_dashboard(out)
% Replay recorded Simscape motion and signals with one shared simulation clock.
% Usage: app=ball_balancer_dashboard(out); app.seek(2); app.play();
required={'ballX','ballY','ballHeight','plateAngleX','plateAngleY','actuatorVoltages','positionErrorsMm'};
for k=1:numel(required),assert(isa(out.get(required{k}),'timeseries'),'Missing logged signal: %s',required{k});end
t0=out.ballX.Time(1);tf=out.ballX.Time(end);assert(tf>t0,'A completed simulation is required.');
scenario=out.runScenario;
if ~isfield(scenario,'GoalMode'),scenario.GoalMode=1;scenario.Amplitude=0;scenario.Period=20;end
modes={'Static position','Circle','Diagonal'};modeName=modes{scenario.GoalMode};
clockTime=t0;anchorTime=t0;speed=1;playing=false;wall=tic;
bg=[.94 .95 .97];ink=[.13 .18 .24];blue=[.05 .36 .78];orange=[.93 .36 .08];
f=figure('Name','Ball balancer | Simscape results dashboard','NumberTitle','off', ...
 'Color',bg,'Position',[70 70 1400 800],'MenuBar','none','ToolBar','none','CloseRequestFcn',@closeApp);
uicontrol(f,'Style','text','String','BALL BALANCER  /  SIMULATION REPLAY','Units','normalized', ...
 'Position',[.035 .937 .93 .04],'BackgroundColor',bg,'ForegroundColor',ink,'FontSize',18,'FontWeight','bold','HorizontalAlignment','left');
summary=sprintf('Shared PID: Kp %.4g   Ki %.4g   Kd %.4g     |     Goal: X %.1f mm, Y %.1f mm',scenario.Gains,1000*scenario.Goal);
summary=[modeName '  |  ' summary];
uicontrol(f,'Style','text','String',summary,'Units','normalized','Position',[.035 .897 .93 .03], ...
 'BackgroundColor',bg,'ForegroundColor',ink,'FontSize',11,'HorizontalAlignment','left');
scene=axes(f,'Position',[.035 .23 .51 .63],'Color',[.88 .88 .88]);hold(scene,'on');
L=.275;h=.004;v=[-L/2 -L/2 -h;L/2 -L/2 -h;L/2 L/2 -h;-L/2 L/2 -h; ...
 -L/2 -L/2 h;L/2 -L/2 h;L/2 L/2 h;-L/2 L/2 h];
faces=[1 4 3 2;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
plate=patch(scene,'Vertices',v,'Faces',faces,'FaceColor',[1 1 1],'EdgeColor',[.72 .74 .77],'FaceLighting','none');
[sx,sy,sz]=sphere(36);ball=surf(scene,.02*sx,.02*sy,.02*sz,'FaceColor',[1 .35 .025], ...
 'EdgeColor','none','FaceLighting','gouraud','AmbientStrength',.55,'SpecularStrength',.15);
pathTime=linspace(0,scenario.Period,180);pathXY=ball_balancer_goal(pathTime,scenario);
goalPath=plot3(scene,nan,nan,nan,'--','Color',[.25 .55 .85],'LineWidth',1,'HandleVisibility','off');
goal=plot3(scene,0,0,0,'+','Color',blue,'MarkerSize',13,'LineWidth',2);
axis(scene,'equal');xlim(scene,[-.20 .20]);ylim(scene,[-.20 .20]);zlim(scene,[.10 .40]);
view(scene,[39 27]);camproj(scene,'orthographic');camlight(scene,'headlight');
xlabel(scene,'World X (m)');ylabel(scene,'World Y (m)');zlabel(scene,'World Z (m)');grid(scene,'on');
title(scene,'Recorded physical motion','Color',ink);
axV=axes(f,'Position',[.625 .595 .345 .255]);
plot(axV,out.actuatorVoltages.Time,squeeze(out.actuatorVoltages.Data),'LineWidth',1.1);stylePlot(axV,'Applied motor voltages','Voltage (V)');
axE=axes(f,'Position',[.625 .245 .345 .255]);
plot(axE,out.positionErrorsMm.Time,squeeze(out.positionErrorsMm.Data),'LineWidth',1.3);stylePlot(axE,'Position error: goal minus camera','Error (mm)');
xlabel(axE,'Simulation time (s)');
cursorV=xline(axV,t0,'--','Color',ink,'LineWidth',1.3,'HandleVisibility','off');
cursorE=xline(axE,t0,'--','Color',ink,'LineWidth',1.3,'HandleVisibility','off');
readout=uicontrol(f,'Style','text','Units','normalized','Position',[.04 .175 .92 .035], ...
 'BackgroundColor',bg,'ForegroundColor',ink,'FontSize',11,'HorizontalAlignment','left');
playButton=uicontrol(f,'Style','pushbutton','String','Play','Units','normalized','Position',[.04 .085 .08 .05],'FontSize',11,'Callback',@toggle);
uicontrol(f,'Style','pushbutton','String','Reset','Units','normalized','Position',[.13 .085 .07 .05],'FontSize',11,'Callback',@reset);
slider=uicontrol(f,'Style','slider','Units','normalized','Position',[.225 .095 .49 .027], ...
 'Min',t0,'Max',tf,'Value',t0,'SliderStep',[min(.01/(tf-t0),1) min(1/(tf-t0),1)],'Callback',@scrub);
timeLabel=uicontrol(f,'Style','text','Units','normalized','Position',[.73 .09 .11 .035], ...
 'BackgroundColor',bg,'ForegroundColor',ink,'FontSize',11);
speedControl=uicontrol(f,'Style','popupmenu','String',{'0.25x','0.5x','1x','2x','4x'}, ...
 'Value',3,'Units','normalized','Position',[.86 .09 .10 .04],'Callback',@changeSpeed);
uicontrol(f,'Style','text','String','Drag the time slider to inspect a frame. Animation and both cursors share the same simulation time.', ...
 'Units','normalized','Position',[.04 .025 .92 .03],'BackgroundColor',bg,'ForegroundColor',[.35 .39 .44],'HorizontalAlignment','left');
playback=timer('ExecutionMode','fixedSpacing','Period',.04,'BusyMode','drop','TimerFcn',@tick);
set(f,'DeleteFcn',@disposeTimer);
app=struct('Figure',f,'seek',@seek,'play',@startPlayback,'pause',@pausePlayback, ...
 'close',@()delete(f),'time',@currentTime,'Timer',playback,'VoltageAxes',axV,'ErrorAxes',axE);
setappdata(f,'BallBalancerDashboard',app);render();

 function value=currentTime
  value=clockTime;
 end
 function stylePlot(ax,caption,label)
  colororder(ax,[blue;orange]);grid(ax,'on');box(ax,'off');xlim(ax,[t0 tf]);
  set(ax,'FontSize',10);title(ax,caption,'Color',ink);ylabel(ax,label);legend(ax,{'X','Y'},'Location','northeast');
 end
 function value=at(signal,t,method)
  value=interp1(signal.Time,squeeze(signal.Data),t,method,'extrap');
 end
 function render
  a=at(out.plateAngleX,clockTime,'linear');b=at(out.plateAngleY,clockTime,'linear');
  Ry=[cos(a) 0 sin(a);0 1 0;-sin(a) 0 cos(a)];
  Rx=[1 0 0;0 cos(b) sin(b);0 -sin(b) cos(b)];R=Ry*Rx;pivot=[0;0;.20];
  set(plate,'Vertices',(R*v.'+pivot).');
  relative=[at(out.ballX,clockTime,'linear');at(out.ballY,clockTime,'linear');at(out.ballHeight,clockTime,'linear')];
  center=pivot+R*relative;
  set(ball,'XData',.02*sx+center(1),'YData',.02*sy+center(2),'ZData',.02*sz+center(3));
  targetXY=ball_balancer_goal(clockTime,scenario);
  target=pivot+R*[targetXY(:);.0045];
  pathWorld=pivot+R*[pathXY.';.0045*ones(1,size(pathXY,1))];
  if scenario.GoalMode~=1,set(goalPath,'XData',pathWorld(1,:),'YData',pathWorld(2,:),'ZData',pathWorld(3,:));end
  set(goal,'XData',target(1),'YData',target(2),'ZData',target(3));
  cursorV.Value=clockTime;cursorE.Value=clockTime;set(slider,'Value',clockTime);
  set(timeLabel,'String',sprintf('%.2f / %.2f s',clockTime,tf));
  volts=at(out.actuatorVoltages,clockTime,'previous');err=at(out.positionErrorsMm,clockTime,'previous');
  set(readout,'String',sprintf('t = %.2f s     |     Voltage X %+.3f V, Y %+.3f V     |     Error X %+.2f mm, Y %+.2f mm',clockTime,volts(1),volts(2),err(1),err(2)));
  drawnow limitrate;
 end
 function tick(~,~)
  clockTime=min(tf,anchorTime+speed*toc(wall));render();
  if clockTime>=tf,pausePlayback();end
 end
 function startPlayback(varargin)
  if ~isgraphics(f),return;end
  if clockTime>=tf,clockTime=t0;end
  anchorTime=clockTime;wall=tic;playing=true;set(playButton,'String','Pause');
  if strcmp(playback.Running,'off'),start(playback);end
 end
 function pausePlayback(varargin)
  if isvalid(playback)&&strcmp(playback.Running,'on'),stop(playback);end
  playing=false;if isgraphics(playButton),set(playButton,'String','Play');end
 end
 function toggle(~,~)
  if playing,pausePlayback();else,startPlayback();end
 end
 function seek(t)
  validateattributes(t,{'numeric'},{'scalar','real','finite'});pausePlayback();clockTime=max(t0,min(tf,t));render();
 end
 function scrub(~,~),seek(get(slider,'Value'));end
 function reset(~,~),seek(t0);end
 function changeSpeed(~,~)
  values=[.25 .5 1 2 4];speed=values(get(speedControl,'Value'));anchorTime=clockTime;wall=tic;
 end
 function closeApp(~,~),delete(f);end
 function disposeTimer(~,~)
  if isvalid(playback),stop(playback);delete(playback);end
 end
end


function xy=ball_balancer_goal(t,scenario)
% Plate-centred goal positions, one [x y] row per simulation time (SI units).
t=t(:);xy=repmat(scenario.Goal,numel(t),1);
if ~isfield(scenario,'GoalMode')||scenario.GoalMode==1,return;end
phase=2*pi*t/scenario.Period;
if scenario.GoalMode==2,xy=xy+scenario.Amplitude*[cos(phase) sin(phase)];
elseif scenario.GoalMode==3,xy=xy+scenario.Amplitude*[sin(phase) sin(phase)];
else,error('BallBalancer:Scenario','Unknown goal mode.');end
end

function app=launch_ball_balancer_live(controller,scenario)
% Keep this file beside ball_balancer_live.slx and run launch_ball_balancer_live.
% Choose a goal, enter your transfer-function coefficients and initial settings.
% Press Start to apply the chosen transfer-function and see the results. Edit the fields and click Run again to retry.
mdl='ball_balancer_live';folder=fileparts(mfilename('fullpath'));
% Simulink resolves the model's string InitFcn through the MATLAB path.
addpath(folder);
if nargin>0&&(ischar(controller)||isstring(controller))
 if strcmp(controller,'setup'),ball_balancer_student_setup(scenario);app=[];return;end
 error('BallBalancerLive:Action','Use launch_ball_balancer_live or a controller coefficient structure and a scenario.');
end
existing=findall(0,'Type','figure','Tag','LiveBallBalancer');
if ~isempty(existing),figure(existing(1));app=getappdata(existing(1),'LiveApp');return;end
load_system(fullfile(folder,[mdl '.slx']));ws=get_param(mdl,'ModelWorkspace');
if nargin==0
 assignin(ws,'studentPromptEnabled',true);
 try,ball_balancer_student_setup(mdl);
 catch ex,close_system(mdl,0);if strcmp(ex.identifier,'BallBalancer:Cancelled'),app=[];return;end;rethrow(ex);end
 controller=struct('Numerator',ws.getVariable('studentControllerNumerator'),'Denominator',ws.getVariable('studentControllerDenominator'));
 scenario=struct('Goal',ws.getVariable('studentGoal'),'Initial',ws.getVariable('studentInitial'), ...
  'GoalMode',ws.getVariable('studentGoalMode'),'Amplitude',ws.getVariable('studentGoalAmplitude'),'Period',ws.getVariable('studentGoalPeriod'));
elseif nargin<2
 scenario=struct('Goal',ws.getVariable('studentGoal'),'Initial',ws.getVariable('studentInitial'), ...
  'GoalMode',ws.getVariable('studentGoalMode'),'Amplitude',ws.getVariable('studentGoalAmplitude'),'Period',ws.getVariable('studentGoalPeriod'));
end
controller=validateController(controller);
if ~isfield(scenario,'GoalMode'),scenario.GoalMode=1;end
if ~isfield(scenario,'Amplitude'),scenario.Amplitude=.04;end
if ~isfield(scenario,'Period'),scenario.Period=20;end
if ~isfield(scenario,'Duration'),scenario.Duration=inf;end
if scenario.GoalMode==1,scenario.Amplitude=0;end
ball_balancer_validate_goal(scenario.GoalMode,scenario.Goal,scenario.Amplitude,scenario.Period);
validateattributes(scenario.Initial,{'numeric'},{'real','finite','size',[1 6]});
assert(all(abs(scenario.Initial(1:2))<=.1175)&&scenario.Initial(3)>=0&&scenario.Initial(3)<=.2,'Initial XY or clearance outside plate limits.');
validateattributes(scenario.Duration,{'numeric'},{'scalar','real','positive'});
scenario.Controller=controller;assignin(ws,'studentPromptEnabled',false);
app=liveDashboard(mdl,scenario);
end

function app=liveDashboard(mdl,scenario)
bg=[.94 .95 .97];ink=[.13 .18 .24];blue=[.05 .36 .78];orange=[.93 .36 .08];
engine=[];runtime=[];clockTimer=[];running=false;busy=false;closing=false;completed=false;cancelStart=false;pendingAction=[];
forcePerMeter=.2;maxForce=.020;maxArrow=maxForce/forcePerMeter;
t=0;wall=tic;anchor=0;lastForce=[nan nan];pulse=[0 0];pulseEnd=-inf;history=zeros(0,16);prefs=[];
state=zeros(1,16);state(1:3)=[scenario.Initial(1:2) .024+scenario.Initial(3)];state(10:11)=ball_balancer_goal(0,scenario);state(12)=.224+scenario.Initial(3);state(13)=1;
plotClock=tic;lastPlotWall=-inf;lastAxesTime=20;
pathLocal=referencePath();
dragging=false;dragStart=[0 0];dragDelta=[0 0];dragZ=.224;center=[0;0;.224];
f=figure('Name','Ball balancer | LIVE Simscape experiment','Tag','LiveBallBalancer','NumberTitle','off', ...
 'Color',bg,'Position',[60 65 1400 820],'MenuBar','none','ToolBar','none','CloseRequestFcn',@closeApp, ...
 'WindowButtonMotionFcn',@mouseMove,'WindowButtonUpFcn',@mouseRelease);
uicontrol(f,'Style','text','String','BALL BALANCER  /  LIVE INTERACTIVE EXPERIMENT','Units','normalized', ...
 'Position',[.035 .943 .93 .035],'BackgroundColor',bg,'ForegroundColor',ink,'FontSize',18,'FontWeight','bold','HorizontalAlignment','left');
uicontrol(f,'Style','text','String','Drag the orange ball and release to push it. Forces affect the running Simscape model.', ...
 'Units','normalized','Position',[.035 .906 .93 .028],'BackgroundColor',bg,'ForegroundColor',ink,'FontSize',11,'HorizontalAlignment','left');
scene=axes(f,'Position',[.035 .24 .51 .63],'Color',[.88 .88 .88]);hold(scene,'on');
L=.275;h=.004;vertices=[-L/2 -L/2 -h;L/2 -L/2 -h;L/2 L/2 -h;-L/2 L/2 -h; ...
 -L/2 -L/2 h;L/2 -L/2 h;L/2 L/2 h;-L/2 L/2 h];
faces=[1 4 3 2;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
plate=patch(scene,'Vertices',vertices,'Faces',faces,'FaceColor','white','EdgeColor',[.7 .73 .77],'FaceLighting','none','HitTest','off');
[sx,sy,sz]=sphere(20);ball=surf(scene,.02*sx,.02*sy,.02*sz,'FaceColor',[1 .35 .025],'EdgeColor','none', ...
 'FaceLighting','gouraud','AmbientStrength',.55,'SpecularStrength',.15,'ButtonDownFcn',@mouseDown,'PickableParts','all','HitTest','on','Tag','PushableBall');
goal=plot3(scene,0,0,0,'+','Color',blue,'MarkerSize',13,'LineWidth',2,'HitTest','off');
path=plot3(scene,nan,nan,nan,'--','Color',blue,'HitTest','off');
arrow=quiver3(scene,0,0,0,0,0,0,0,'Color',[.1 .5 .15],'LineWidth',2,'MaxHeadSize',.7,'Visible','off','HitTest','off','Tag','ForceArrow');
axis(scene,'equal');xlim(scene,[-.2 .2]);ylim(scene,[-.2 .2]);zlim(scene,[.1 .4]);view(scene,[39 27]);camproj(scene,'orthographic');camlight(scene,'headlight');grid(scene,'on');
xlabel(scene,'World X (m)');ylabel(scene,'World Y (m)');zlabel(scene,'World Z (m)');
if exist('disableDefaultInteractivity','file'),disableDefaultInteractivity(scene);end
axV=axes(f,'Position',[.625 .595 .345 .26]);linesV=plot(axV,nan,nan,nan,nan,'LineWidth',1.1);style(axV,'Applied motor voltages','Voltage (V)');
axE=axes(f,'Position',[.625 .25 .345 .26]);linesE=plot(axE,nan,nan,nan,nan,'LineWidth',1.1);style(axE,'Position Error','Error (mm)');xlabel(axE,'Simulation time (s)');
readout=uicontrol(f,'Style','text','Units','normalized','Position',[.04 .187 .92 .032],'BackgroundColor',bg,'HorizontalAlignment','left','FontSize',11);
startButton=uicontrol(f,'Style','pushbutton','String','Start','Units','normalized','Position',[.04 .105 .08 .05],'Callback',@toggle,'FontSize',11);
uicontrol(f,'Style','pushbutton','String','Reset','Units','normalized','Position',[.13 .105 .07 .05],'Callback',@reset);
uicontrol(f,'Style','text','String','Reference','Units','normalized','Position',[.225 .155 .15 .025],'BackgroundColor',bg,'HorizontalAlignment','left');
reference=uicontrol(f,'Style','popupmenu','String',{'Static position','Circle','Diagonal'},'Value',scenario.GoalMode, ...
 'Units','normalized','Position',[.225 .108 .15 .04],'Callback',@changed);
fields=gobjects(1,4);labels={'Centre X (mm)','Centre Y (mm)','Radius / half-span (mm)','Cycle period (s)'};
values=[1000*scenario.Goal 1000*max(.001,scenario.Amplitude) scenario.Period];
for k=1:4
 left=.405+(k-1)*.13;
 uicontrol(f,'Style','text','String',labels{k},'Units','normalized','Position',[left .155 .125 .025],'BackgroundColor',bg,'FontSize',9,'HorizontalAlignment','left');
 fields(k)=uicontrol(f,'Style','edit','String',num2str(values(k),8),'Units','normalized','Position',[left .108 .11 .04], ...
  'BackgroundColor','white','Callback',@changed,'KeyReleaseFcn',@changed);
end
uicontrol(f,'Style','text','String','Shared C(s): error (m) -> tilt (rad). Coefficients in descending powers of s.', ...
 'Units','normalized','Position',[.04 .066 .57 .024],'BackgroundColor',bg,'HorizontalAlignment','left','FontSize',9);
controllerFields=gobjects(1,2);names={'Numerator','Denominator'};
coefficients={scenario.Controller.Numerator,scenario.Controller.Denominator};
for k=1:2
 left=.04+(k-1)*.30;
 uicontrol(f,'Style','text','String',names{k},'Units','normalized','Position',[left .026 .075 .03],'BackgroundColor',bg,'HorizontalAlignment','left');
 controllerFields(k)=uicontrol(f,'Style','edit','String',mat2str(coefficients{k},10),'Units','normalized', ...
  'Position',[left+.08 .027 .205 .033],'BackgroundColor','white','Callback',@changed,'KeyReleaseFcn',@changed, ...
  'TooltipString','Finite real coefficients, e.g. [1 2 3]. Proper continuous-time C(s); denominator must be nonzero.');
end
runButton=uicontrol(f,'Style','pushbutton','String','Run again','Units','normalized','Position',[.64 .039 .11 .043],'FontWeight','bold','Callback',@rerun);
normal=runButton.BackgroundColor;status=uicontrol(f,'Style','text','String','Ready. Start initializes the physical simulation.', ...
 'Units','normalized','Position',[.765 .025 .21 .055],'BackgroundColor',bg,'FontSize',9);
% Schedule only after the previous callback returns, leaving time for UI events.
clockTimer=timer('ExecutionMode','singleShot','StartDelay',.005,'TimerFcn',@tick,'StopFcn',@scheduleNext);
set(f,'DeleteFcn',@dispose);applyFieldEnables();render();
app=struct('Figure',f,'start',@startLive,'pause',@pauseLive,'reset',@reset,'rerun',@rerun,'push',@push, ...
 'advance',@advance,'results',@results,'time',@currentTime,'close',@closeApp,'ControllerFields',controllerFields, ...
 'ReferenceControl',reference,'ReferenceFields',fields,'RunButton',runButton,'Timer',clockTimer,'Ball',ball,'Scene',scene);
setappdata(f,'LiveApp',app);

 function value=currentTime,value=t;end
 function value=results
  value=struct('Time',history(:,16),'Position',history(:,1:3),'PlateAngles',history(:,4:5), ...
   'MotorVoltages',history(:,6:7),'PositionErrorMm',history(:,8:9),'Goal',history(:,10:11), ...
   'WorldZ',history(:,12),'ActuatorsEnabled',history(:,13),'PushForce',history(:,14:15),'Scenario',scenario);
 end
 function style(ax,caption,label)
  colororder(ax,[blue;orange]);title(ax,caption);ylabel(ax,label);grid(ax,'on');xlim(ax,[0 20]);legend(ax,{'X','Y'},'Location','northeast');
 end
 function initializeEngine
  if ~isempty(engine)&&~isempty(runtime),return;end
  busy=true;status.String='Initializing Simscape...';drawnow;
  if closing||~isgraphics(f),busy=false;dispose();return;end
  if isempty(prefs),prefs=struct('Autosave',get_param(0,'AutoSaveOptions'),'FileGen',Simulink.fileGenControl('getConfig'));
  opt=prefs.Autosave;opt.SaveOnModelUpdate=false;set_param(0,'AutoSaveOptions',opt);
  Simulink.fileGenControl('set','CacheFolder',fullfile(tempdir,'BallBalancerLiveCache'),'CodeGenFolder',fullfile(tempdir,'BallBalancerLiveCode'),'createDir',true);end
  if isempty(engine)
  ws=get_param(mdl,'ModelWorkspace');assignin(ws,'studentPromptEnabled',false);
  assignController(ws,scenario.Controller);assignin(ws,'studentGoal',scenario.Goal);assignin(ws,'studentInitial',scenario.Initial);
  assignin(ws,'studentGoalMode',scenario.GoalMode);assignin(ws,'studentGoalAmplitude',scenario.Amplitude);assignin(ws,'studentGoalPeriod',scenario.Period);
  engine=simulation(mdl);end
  [A,B,C,D]=controllerRealization(scenario.Controller);
  parameters={'studentControllerNumerator',scenario.Controller.Numerator;'studentControllerDenominator',scenario.Controller.Denominator;'studentControllerA',A;'studentControllerB',B;'studentControllerC',C;'studentControllerD',D};
  for q=1:size(parameters,1),engine=setVariable(engine,parameters{q,1},parameters{q,2},'Workspace',mdl);end
  if strcmpi(string(engine.Status),'Inactive'),engine=setModelParameter(engine,'FastRestart','on','StopTime',num2str(scenario.Duration,17),'EnablePacing','off','SimMechanicsOpenEditorOnUpdate','off');end
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push X'],'Value','0');
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push Y'],'Value','0');
  if strcmpi(string(engine.Status),'Inactive'),initialize(engine);end
  step(engine,NumberOfSteps=1);runtime=get_param([mdl '/Live state tap'],'RuntimeObject');
  lastForce=[0 0];if pulseEnd>0&&any(pulse~=0),pulseEnd=engine.Time+pulseEnd;end
  sample();busy=false;status.String='Live physics ready. Drag the ball to push it.';
 end
 function sample
  state=double(runtime.OutputPort(1).Data(:)).';t=state(16);
  if isempty(history)||t>history(end,16)+1e-8,history(end+1,:)=state;else,history(end,:)=state;end
  history=history(history(:,16)>=t-120,:);
 end
 function setForce(force)
  if isequal(force,lastForce),return;end
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push X'],'Value',num2str(force(1),17));
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push Y'],'Value',num2str(force(2),17));lastForce=force;
 end
 function integrate(count)
  while count>0
   force=[0 0];batch=count;
   if engine.Time<pulseEnd
    force=pulse;batch=min(batch,max(1,ceil((pulseEnd-engine.Time)/.01-1e-8)));
   end
   setForce(force);finished=step(engine,NumberOfSteps=batch);sample();count=count-batch;
   if finished,completed=true;pauseLive();status.String='Trial complete. Reset or Run again for a new trial.';break;end
  end
 end
 function tick(~,~)
  if busy||closing||~running,return;end
  busy=true;
  try
   target=anchor+toc(wall);count=max(0,min(5,floor((target-engine.Time)/.01)));
   if count>0,integrate(count);end
   render();
  catch ex
   pauseLive();if isgraphics(status),status.String=['Simulation stopped: ' ex.message];end
   warning('BallBalancerLive:Simulation','%s',ex.message);
  end
  busy=false;
  if closing,dispose();return;end
  if ~isempty(pendingAction),action=pendingAction;pendingAction=[];action();end
  if ~closing,drawnow;end
 end
 function scheduleNext(varargin)
  if closing,if ~busy,dispose();end;return;end
  if running&&isvalid(clockTimer)&&strcmp(clockTimer.Running,'off'),start(clockTimer);end
 end
 function startLive(varargin)
  if busy||closing,return;end
  if completed,reset();end
  cancelStart=false;startButton.String='Cancel';
  try,initializeEngine();catch ex,busy=false;stopEngine();status.String=['Initialization failed: ' ex.message];rethrow(ex);end
  if closing,dispose();return;end
  if isempty(engine)||cancelStart,startButton.String='Start';return;end
  anchor=engine.Time;wall=tic;running=true;startButton.String='Pause';
  if strcmp(clockTimer.Running,'off'),start(clockTimer);end
 end
 function pauseLive(varargin)
  cancelStart=true;running=false;if ~busy&&~isempty(clockTimer)&&isvalid(clockTimer),stop(clockTimer);end
  if isgraphics(startButton),startButton.String='Start';end
  if ~closing&&isgraphics(status)&&~isempty(engine),status.String='Paused. Start continues the current physical state.';end
 end
 function toggle(~,~),if running||busy,pauseLive();else,startLive();end,end
 function advance(seconds)
  validateattributes(seconds,{'numeric'},{'scalar','real','finite','positive'});pauseLive();initializeEngine();integrate(round(seconds/.01));render();
 end
 function push(force,duration)
  validateattributes(force,{'numeric'},{'real','finite','size',[1 2]});validateattributes(duration,{'numeric'},{'scalar','real','finite','positive'});
  if norm(force)>maxForce,force=force*maxForce/norm(force);end
  pulse=force;if isempty(engine),pulseEnd=duration;else,pulseEnd=engine.Time+duration;end
  status.String=sprintf('Push queued: X %+.4f N, Y %+.4f N (%.2f s).',force,duration);
 end
 function stopEngine
  if ~isempty(engine)
   try
    if ~strcmpi(string(engine.Status),'Inactive'),terminate(engine);end
   catch
   end
   engine=[];runtime=[];
  end
  if ~isempty(prefs)
   set_param(0,'AutoSaveOptions',prefs.Autosave);Simulink.fileGenControl('setConfig','config',prefs.FileGen);prefs=[];
  end
 end
 function reset(varargin)
  if busy,pendingAction=@reset;pauseLive();return;end
  pauseLive();
  if ~isempty(engine),stop(engine);runtime=[];end
  completed=false;t=0;lastPlotWall=-inf;lastAxesTime=20;set(axV,'XLim',[0 20]);set(axE,'XLim',[0 20]);history=zeros(0,16);pulse=[0 0];pulseEnd=-inf;
  state=zeros(1,16);state(1:3)=[scenario.Initial(1:2) .024+scenario.Initial(3)];state(10:11)=ball_balancer_goal(0,scenario);state(12)=.224+scenario.Initial(3);state(13)=1;
  status.String='Reset. Start begins a fresh physical trial.';render();
 end
 function rerun(varargin)
  if busy,pendingAction=@rerun;pauseLive();return;end
  candidate=scenario;values=zeros(1,4);
  for n=1:4,values(n)=str2double(fields(n).String);end
  candidate.GoalMode=reference.Value;candidate.Goal=values(1:2)/1000;
  candidate.Amplitude=values(3)/1000;candidate.Period=values(4);
  if candidate.GoalMode==1,candidate.Amplitude=0;candidate.Period=scenario.Period;end
  try
   candidate.Controller=validateController(struct('Numerator',parseCoefficients(controllerFields(1).String), ...
    'Denominator',parseCoefficients(controllerFields(2).String)));
   ball_balancer_validate_goal(candidate.GoalMode,candidate.Goal,candidate.Amplitude,candidate.Period);
  catch ex,status.String=ex.message;return;end
  pauseLive();
  if max(1,numel(candidate.Controller.Denominator)-1)~=max(1,numel(scenario.Controller.Denominator)-1)||candidate.GoalMode~=scenario.GoalMode||~isequal(candidate.Goal,scenario.Goal)||candidate.Amplitude~=scenario.Amplitude||candidate.Period~=scenario.Period,stopEngine();end
  scenario=candidate;pathLocal=referencePath();
  controllerFields(1).String=mat2str(scenario.Controller.Numerator,10);controllerFields(2).String=mat2str(scenario.Controller.Denominator,10);
  reset();startLive();runButton.BackgroundColor=normal;
 end
 function changed(varargin)
  applyFieldEnables();runButton.BackgroundColor=[.78 .94 .78];status.String='Settings changed. Run again starts a new trial.';
 end
 function applyFieldEnables
  if reference.Value==1,set(fields(3:4),'Enable','off');else,set(fields(3:4),'Enable','on');end
 end
 function point=mousePoint(event)
  if nargin>0&&(isfield(event,'IntersectionPoint')||isprop(event,'IntersectionPoint'))
   hit=event.IntersectionPoint;point=hit(1:2);return
  end
  ray=scene.CurrentPoint;direction=ray(2,:)-ray(1,:);
  if abs(direction(3))<1e-10,point=ray(1,1:2);else
   q=ray(1,:)+(dragZ-ray(1,3))/direction(3)*direction;point=q(1:2);
  end
 end
 function mouseDown(~,event)
  if closing,return;end
  dragging=true;dragZ=center(3);
  if isfield(event,'IntersectionPoint')||isprop(event,'IntersectionPoint'),hit=event.IntersectionPoint;dragZ=hit(3);end
  dragStart=mousePoint(event);dragDelta=[0 0];arrow.Visible='on';
 end
 function mouseMove(~,event)
  if ~dragging||~isgraphics(f),return;end
  dragDelta=mousePoint(event)-dragStart;
  if norm(dragDelta)>maxArrow,dragDelta=dragDelta*maxArrow/norm(dragDelta);end
  set(arrow,'XData',center(1),'YData',center(2),'ZData',center(3),'UData',dragDelta(1),'VData',dragDelta(2),'WData',0);
  status.String=sprintf('Release to push: %.1f mN (arrow length %.1f cm).',1000*forcePerMeter*norm(dragDelta),100*norm(dragDelta));
  drawnow limitrate;
 end
 function mouseRelease(~,event)
  if ~dragging,return;end
  mouseMove([],event);dragging=false;arrow.Visible='off';
  if norm(dragDelta)>1e-4,push(forcePerMeter*dragDelta,.08);else,status.String='Click and drag the ball, then release to push.';end
 end
 function points=referencePath
  xy=ball_balancer_goal(linspace(0,scenario.Period,150),scenario);
  points=[xy.';.0045*ones(1,size(xy,1))];
 end
 function render
  a=state(4);b=state(5);R=[cos(a) 0 sin(a);0 1 0;-sin(a) 0 cos(a)]*[1 0 0;0 cos(b) sin(b);0 -sin(b) cos(b)];
  pivot=[0;0;.2];set(plate,'Vertices',(R*vertices.'+pivot).');center=pivot+R*state(1:3).';
  set(ball,'XData',.02*sx+center(1),'YData',.02*sy+center(2),'ZData',.02*sz+center(3));
  xy=ball_balancer_goal(t,scenario);p=pivot+R*[xy(:);.0045];set(goal,'XData',p(1),'YData',p(2),'ZData',p(3));
  p=pivot+R*pathLocal;
  if scenario.GoalMode==1,path.Visible='off';else,set(path,'Visible','on','XData',p(1,:),'YData',p(2,:),'ZData',p(3,:));end
  now=toc(plotClock);
  if now-lastPlotWall>=.05||lastPlotWall<0
   lastPlotWall=now;visible=history(:,16)>=t-20;display=history(visible,:);
   for n=1:2
    set(linesV(n),'XData',display(:,16),'YData',display(:,5+n));set(linesE(n),'XData',display(:,16),'YData',display(:,7+n));
   end
   if t>lastAxesTime+.25
    lastAxesTime=t;set(axV,'XLim',[max(0,t-20) t]);set(axE,'XLim',[max(0,t-20) t]);
   end
   readout.String=sprintf('LIVE t = %.2f s | Voltage X %+.3f V, Y %+.3f V | Error X %+.2f mm, Y %+.2f mm | Push X %+.4f N, Y %+.4f N',t,state(6:9),state(14:15));
  end
  if dragging,set(arrow,'XData',center(1),'YData',center(2),'ZData',center(3));end
  if state(13)==0,status.String='Actuators OFF: ball crossed below world Z = 0. Reset to re-enable.';end
  % The timer yields to input after releasing its busy guard.
  if ~busy,drawnow limitrate;end
 end
 function closeApp(varargin)
  closing=true;running=false;
  if busy,return;end
  dispose();
 end
 function dispose(varargin)
  closing=true;pauseLive();if ~isempty(clockTimer)&&isvalid(clockTimer),delete(clockTimer);end
  stopEngine();if bdIsLoaded(mdl),close_system(mdl,0);end
  if isgraphics(f),set(f,'DeleteFcn',[]);delete(f);end
 end
end

function ball_balancer_student_setup(mdl)
% Select task FIRST; apply all settings atomically after validation.
ws=get_param(mdl,'ModelWorkspace');controller=struct('Numerator',ws.getVariable('studentControllerNumerator'), ...
 'Denominator',ws.getVariable('studentControllerDenominator'));
goal=ws.getVariable('studentGoal');initial=ws.getVariable('studentInitial');
mode=ws.getVariable('studentGoalMode');amp=ws.getVariable('studentGoalAmplitude');period=ws.getVariable('studentGoalPeriod');
if ws.getVariable('studentPromptEnabled') && ~strcmp(get_param(mdl,'SimulationStatus'),'updating')
 [selection,ok]=listdlg('PromptString','Select the goal for this simulation:', ...
  'SelectionMode','single','ListString',{'1. Static position goal','2. Follow a circle','3. Follow a diagonal'}, ...
  'InitialValue',mode,'ListSize',[320 95],'Name','Choose simulation goal');
 if ~ok,error('BallBalancer:Cancelled','Simulation cancelled; no settings were applied.');end
 mode=selection;
 controller=askController(struct('Numerator',0,'Denominator',1));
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
controller=validateController(controller);
validateattributes(goal,{'numeric'},{'real','finite','size',[1 2]});
validateattributes(initial,{'numeric'},{'real','finite','size',[1 6]});
assert(all(abs(goal)<=.1175)&&all(abs(initial(1:2))<=.1175)&&initial(3)>=0&&initial(3)<=.2, ...
 'BallBalancer:Scenario','Goal/initial XY must fit the ball on the plate; clearance must be 0 to 0.2 m.');
assignin(ws,'studentGoalMode',mode);assignin(ws,'studentGoalAmplitude',amp);assignin(ws,'studentGoalPeriod',period);
assignController(ws,controller);assignin(ws,'studentGoal',goal);assignin(ws,'studentInitial',initial);
fprintf('\nShared controller C(s): numerator %s / denominator %s\n',mat2str(controller.Numerator),mat2str(controller.Denominator));
fprintf('Goal = [%.1f %.1f] mm\n',goal*1000);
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



function xy=ball_balancer_goal(t,scenario)
% Plate-centred goal positions, one [x y] row per simulation time (SI units).
t=t(:);xy=repmat(scenario.Goal,numel(t),1);
if ~isfield(scenario,'GoalMode')||scenario.GoalMode==1,return;end
phase=2*pi*t/scenario.Period;
if scenario.GoalMode==2,xy=xy+scenario.Amplitude*[cos(phase) sin(phase)];
elseif scenario.GoalMode==3,xy=xy+scenario.Amplitude*[sin(phase) sin(phase)];
else,error('BallBalancer:Scenario','Unknown goal mode.');end
end

function controller=askController(controller)
defaults={mat2str(controller.Numerator),mat2str(controller.Denominator)};
while true
 answer=inputdlg({'Numerator coefficients (descending powers of s)','Denominator coefficients (descending powers of s)'}, ...
  'Shared X/Y C(s): error (m) to desired tilt (rad)',[1 65],defaults);
 if isempty(answer),error('BallBalancer:Cancelled','Simulation cancelled; no settings were applied.');end
 try
  controller=validateController(struct('Numerator',parseCoefficients(answer{1}),'Denominator',parseCoefficients(answer{2})));return
 catch ex,uiwait(errordlg(ex.message,'Check your controller','modal'));defaults=answer;end
end
end

function coefficients=parseCoefficients(text)
% Parse numeric literals only; student input must never execute MATLAB code.
text=strtrim(char(text));
if startsWith(text,'[')&&endsWith(text,']'),text=strtrim(text(2:end-1));end
pattern='^[+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$';
tokens=regexp(text,'[\s,]+','split');
assert(~isempty(text)&&all(~cellfun('isempty',regexp(tokens,pattern,'once'))), ...
 'BallBalancer:Controller','Enter numeric coefficients such as [1 2 3], using spaces or commas. Expressions and commands are not accepted.');
coefficients=cellfun(@str2double,tokens);
assert(all(isfinite(coefficients)),'BallBalancer:Controller','Controller coefficients must be finite real numbers.');
end

function controller=validateController(controller)
assert(isstruct(controller)&&isscalar(controller)&&isfield(controller,'Numerator')&&isfield(controller,'Denominator'), ...
 'BallBalancer:Controller','Provide struct(''Numerator'', [...], ''Denominator'', [...]) for a continuous-time C(s).');
n=controller.Numerator;d=controller.Denominator;
validateattributes(n,{'numeric'},{'vector','real','finite','nonempty'});
validateattributes(d,{'numeric'},{'vector','real','finite','nonempty'});
n=full(double(n(:).'));d=full(double(d(:).'));
first=find(d~=0,1);assert(~isempty(first),'BallBalancer:Controller','The denominator cannot be all zeros.');d=d(first:end);
first=find(n~=0,1);if isempty(first),n=0;else,n=n(first:end);end
assert(numel(n)<=numel(d),'BallBalancer:Controller', ...
 'C(s) must be proper: numerator degree cannot exceed denominator degree. Add a derivative filter for an ideal PID.');
n=n/d(1);d=d/d(1);assert(all(isfinite([n d])),'BallBalancer:Controller','Coefficient normalization overflowed. Rescale the coefficients.');
controller=struct('Numerator',n,'Denominator',d);
controllerRealization(controller);
end

function [A,B,C,D]=controllerRealization(controller)
% Separate feedthrough keeps zero/nonzero numerators tunable in Fast Restart.
a=controller.Denominator;n=numel(a)-1;
b=[zeros(1,numel(a)-numel(controller.Numerator)) controller.Numerator];D=b(1);
if n==0,A=-1;B=0;C=0;return;end
A=[-a(2:end);eye(n-1) zeros(n-1,1)];B=[1;zeros(n-1,1)];C=b(2:end)-D*a(2:end);
assert(all(isfinite([A(:);B(:);C(:);D])),'BallBalancer:Controller','Controller realization overflowed. Rescale the coefficients.');
end

function assignController(ws,controller)
[A,B,C,D]=controllerRealization(controller);
assignin(ws,'studentControllerNumerator',controller.Numerator);assignin(ws,'studentControllerDenominator',controller.Denominator);
assignin(ws,'studentControllerA',A);assignin(ws,'studentControllerB',B);assignin(ws,'studentControllerC',C);assignin(ws,'studentControllerD',D);
end

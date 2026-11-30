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
 scenario.ServoController=struct('Numerator',ws.getVariable('studentServoNumerator'),'Denominator',ws.getVariable('studentServoDenominator'));
elseif nargin<2
 scenario=struct('Goal',ws.getVariable('studentGoal'),'Initial',ws.getVariable('studentInitial'), ...
  'GoalMode',ws.getVariable('studentGoalMode'),'Amplitude',ws.getVariable('studentGoalAmplitude'),'Period',ws.getVariable('studentGoalPeriod'));
end
controller=validateController(controller);
if ~isfield(scenario,'ServoController'),scenario.ServoController=struct('Numerator',0,'Denominator',1);end
scenario.ServoController=validateController(scenario.ServoController);
if ~isfield(scenario,'GoalMode'),scenario.GoalMode=1;end
if ~isfield(scenario,'Amplitude'),scenario.Amplitude=.04;end
if ~isfield(scenario,'Period'),scenario.Period=20;end
if ~isfield(scenario,'Duration'),scenario.Duration=inf;end
scenario=fixedScenario(scenario);scenario.Initial=randomInitial();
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
f=figure('Name','Ball balancer | LIVE Simscape simulation','Tag','LiveBallBalancer','NumberTitle','off', ...
 'Color',bg,'Position',[60 65 1400 820],'MenuBar','none','ToolBar','none','CloseRequestFcn',@closeApp, ...
 'WindowButtonMotionFcn',@mouseMove,'WindowButtonUpFcn',@mouseRelease);
uicontrol(f,'Style','text','String','BALL BALANCER  /  LIVE SIMULATION','Units','normalized', ...
 'Position',[.035 .943 .93 .035],'BackgroundColor',bg,'ForegroundColor',ink,'FontSize',18,'FontWeight','bold','HorizontalAlignment','left');
errorLabel=uicontrol(f,'Style','text','String','','Tag','SimulationError','Units','normalized', ...
 'Position',[.625 .875 .345 .06],'BackgroundColor',bg,'ForegroundColor',[.8 0 0], ...
 'HorizontalAlignment','left','FontSize',10);
scene=axes(f,'Position',[.035 .28 .51 .59],'Color',[.88 .88 .88]);hold(scene,'on');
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
axE=axes(f,'Position',[.625 .32 .345 .19]);linesE=plot(axE,nan,nan,nan,nan,'LineWidth',1.1);style(axE,'Position Error','Error (m)');xlabel(axE,'Simulation time (s)');
readout=uicontrol(f,'Style','text','Tag','SimulationReadout','Units','normalized','Position',[.04 .18 .92 .06],'BackgroundColor',bg,'HorizontalAlignment','left','FontSize',11);
startButton=uicontrol(f,'Style','pushbutton','String','Start','Units','normalized','Position',[.04 .105 .08 .05],'Callback',@toggle,'FontSize',11);
uicontrol(f,'Style','pushbutton','String','Reset','Units','normalized','Position',[.13 .105 .07 .05],'Callback',@reset);
uicontrol(f,'Style','text','String','Reference','Units','normalized','Position',[.225 .15 .15 .03],'BackgroundColor',bg,'HorizontalAlignment','left');
reference=uicontrol(f,'Style','popupmenu','String',{'Static','Circle','Diagonal'},'Value',scenario.GoalMode, ...
 'Units','normalized','Position',[.225 .108 .15 .04],'Callback',@changed);
fields=gobjects(1,0);
controllerFields=gobjects(1,4);names={'Ball balancer controller num.','Ball balancer controller den.','Servo controller num.','Servo controller den.'};
coefficients={scenario.Controller.Numerator,scenario.Controller.Denominator,scenario.ServoController.Numerator,scenario.ServoController.Denominator};
for k=1:4
 left=.04+(k<=2)*.43;bottom=.027+mod(k,2)*.045;
 uicontrol(f,'Style','text','String',names{k},'Units','normalized','Position',[left bottom .21 .03],'BackgroundColor',bg,'HorizontalAlignment','left');
 controllerFields(k)=uicontrol(f,'Style','edit','String',mat2str(coefficients{k},10),'Units','normalized', ...
  'Position',[left+.215 bottom .17 .035],'BackgroundColor','white','Callback',@changed,'KeyReleaseFcn',@changed);
end
runButton=uicontrol(f,'Style','pushbutton','String','Run again','Units','normalized','Position',[.86 .074 .12 .043],'FontWeight','bold','Callback',@rerun);
normal=runButton.BackgroundColor;status=uicontrol(f,'Style','text','String','Ready.', ...
 'Units','normalized','Position',[.86 .012 .12 .055],'BackgroundColor',bg,'FontSize',9);
% Schedule only after the previous callback returns, leaving time for UI events.
clockTimer=timer('ExecutionMode','singleShot','StartDelay',.005,'TimerFcn',@tick,'StopFcn',@scheduleNext);
set(findall(f,'Type','uicontrol'),'FontSize',14);
set(findall(f,'Type','axes'),'FontSize',13);
set(findall(f,'Style','text','String','BALL BALANCER  /  LIVE SIMULATION'),'FontSize',23);
set(f,'DeleteFcn',@dispose);applyFieldEnables();render();
app=struct('Figure',f,'start',@startLive,'pause',@pauseLive,'reset',@reset,'rerun',@rerun,'push',@push, ...
 'advance',@advance,'results',@results,'time',@currentTime,'close',@closeApp,'ControllerFields',controllerFields, ...
 'ReferenceControl',reference,'ReferenceFields',fields,'RunButton',runButton,'Timer',clockTimer,'Ball',ball,'Scene',scene);
setappdata(f,'LiveApp',app);

 function value=currentTime,value=t;end
 function value=results
  value=struct('Time',history(:,16),'Position',history(:,1:3),'PlateAngles',history(:,4:5), ...
   'MotorVoltages',history(:,6:7),'PositionErrorM',history(:,8:9),'Goal',history(:,10:11), ...
   'WorldZ',history(:,12),'ActuatorsEnabled',history(:,13),'PushForce',history(:,14:15),'Scenario',scenario);
 end
 function style(ax,caption,label)
  colororder(ax,[blue;orange]);title(ax,caption);ylabel(ax,label);grid(ax,'on');xlim(ax,[0 20]);legend(ax,{'X','Y'},'Location','northeast');
 end
 function initializeEngine
  if ~isempty(engine)&&~isempty(runtime),return;end
  busy=true;errorLabel.String='';status.String='Initializing Simscape...';drawnow;
  if closing||~isgraphics(f),busy=false;dispose();return;end
  if isempty(prefs),prefs=struct('Autosave',get_param(0,'AutoSaveOptions'),'FileGen',Simulink.fileGenControl('getConfig'));
  opt=prefs.Autosave;opt.SaveOnModelUpdate=false;set_param(0,'AutoSaveOptions',opt);
  Simulink.fileGenControl('set','CacheFolder',fullfile(tempdir,'BallBalancerLiveCache'),'CodeGenFolder',fullfile(tempdir,'BallBalancerLiveCode'),'createDir',true);end
  if isempty(engine)
  ws=get_param(mdl,'ModelWorkspace');assignin(ws,'studentPromptEnabled',false);
  assignController(ws,scenario.Controller);assignServo(ws,scenario.ServoController);assignin(ws,'studentGoal',scenario.Goal);assignin(ws,'studentInitial',scenario.Initial);
  assignin(ws,'studentGoalMode',scenario.GoalMode);assignin(ws,'studentGoalAmplitude',scenario.Amplitude);assignin(ws,'studentGoalPeriod',scenario.Period);
  engine=simulation(mdl);end
  [A,B,C,D]=controllerRealization(scenario.Controller);
  parameters={'studentControllerNumerator',scenario.Controller.Numerator;'studentControllerDenominator',scenario.Controller.Denominator;'studentControllerA',A;'studentControllerB',B;'studentControllerC',C;'studentControllerD',D};
  [A,B,C,D]=controllerRealization(scenario.ServoController);
  parameters=[parameters;{'studentServoNumerator',scenario.ServoController.Numerator;'studentServoDenominator',scenario.ServoController.Denominator;'studentServoA',A;'studentServoB',B;'studentServoC',C;'studentServoD',D}];
  for q=1:size(parameters,1),engine=setVariable(engine,parameters{q,1},parameters{q,2},'Workspace',mdl);end
  if strcmpi(string(engine.Status),'Inactive'),engine=setModelParameter(engine,'FastRestart','on','StopTime',num2str(scenario.Duration,17),'EnablePacing','off','SimMechanicsOpenEditorOnUpdate','off');end
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push X'],'Value','0');
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push Y'],'Value','0');
  if strcmpi(string(engine.Status),'Inactive'),initialize(engine);end
  step(engine,NumberOfSteps=1);runtime=get_param([mdl '/Live state tap'],'RuntimeObject');
  lastForce=[0 0];if pulseEnd>0&&any(pulse~=0),pulseEnd=engine.Time+pulseEnd;end
  sample();busy=false;status.String='Live physics ready.';
 end
 function sample
  state=double(runtime.OutputPort(1).Data(:)).';t=state(16);
  state(8:9)=state(8:9)/1000; % Model monitor signals are logged in millimetres.
  if isempty(history)||t>history(end,16)+1e-8,history(end+1,:)=state;else,history(end,:)=state;end
  history=history(history(:,16)>=t-120,:);
 end
 function setForce(force)
  if isequal(force,lastForce),return;end
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push X'],'Value',num2str(force(1),17));
  engine=setBlockParameter(engine,[mdl '/3D contact plant/Push Y'],'Value',num2str(force(2),17));lastForce=force;
 end
 function integrate(count)
  while count>0&&~completed
   force=[0 0];batch=min(count,5);
   if engine.Time<pulseEnd
    force=pulse;batch=min(batch,max(1,ceil((pulseEnd-engine.Time)/.01-1e-8)));
   end
   setForce(force);finished=step(engine,NumberOfSteps=batch);sample();count=count-batch;
   if state(13)==0||finished
    completed=true;pauseLive();status.String='Trial complete.';break
   end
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
   completed=true;pauseLive();if isgraphics(errorLabel),errorLabel.String=['System failed: ' ex.message];end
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
  try,initializeEngine();catch ex,busy=false;stopEngine();completed=true;updateReadout();startButton.String='Start';status.String='';errorLabel.String=['System will fail: ' ex.message];return;end
  if closing,dispose();return;end
  if isempty(engine)||cancelStart,startButton.String='Start';return;end
  anchor=engine.Time;wall=tic;running=true;startButton.String='Pause';updateReadout();
  if strcmp(clockTimer.Running,'off'),start(clockTimer);end
 end
 function pauseLive(varargin)
  cancelStart=true;running=false;if ~busy&&~isempty(clockTimer)&&isvalid(clockTimer),stop(clockTimer);end
  if isgraphics(startButton),startButton.String='Start';end
  if ~closing&&isgraphics(status)&&~isempty(engine),status.String='Paused.';end
  updateReadout();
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
  % Reference Fcn expressions are nontunable; discard their compiled values.
  if bdIsLoaded(mdl),set_param(mdl,'FastRestart','off');end
  if ~isempty(prefs)
   set_param(0,'AutoSaveOptions',prefs.Autosave);Simulink.fileGenControl('setConfig','config',prefs.FileGen);prefs=[];
  end
 end
 function reset(varargin)
  if busy,pendingAction=@reset;pauseLive();return;end
  pauseLive();
  stopEngine();scenario.Initial=randomInitial();
  completed=false;t=0;lastPlotWall=-inf;lastAxesTime=20;set(axV,'XLim',[0 20]);set(axE,'XLim',[0 20]);history=zeros(0,16);pulse=[0 0];pulseEnd=-inf;
  state=zeros(1,16);state(1:3)=[scenario.Initial(1:2) .024+scenario.Initial(3)];state(10:11)=ball_balancer_goal(0,scenario);state(12)=.224+scenario.Initial(3);state(13)=1;
  errorLabel.String='';status.String='Reset.';render();
 end
 function rerun(varargin)
  if busy,pendingAction=@rerun;pauseLive();return;end
  candidate=scenario;candidate.GoalMode=reference.Value;candidate=fixedScenario(candidate);
  try
   candidate.Controller=validateController(struct('Numerator',parseCoefficients(controllerFields(1).String), ...
    'Denominator',parseCoefficients(controllerFields(2).String)));
   candidate.ServoController=validateController(struct('Numerator',parseCoefficients(controllerFields(3).String),'Denominator',parseCoefficients(controllerFields(4).String)));
   ball_balancer_validate_goal(candidate.GoalMode,candidate.Goal,candidate.Amplitude,candidate.Period);
  catch ex,errorLabel.String=['System will fail: ' ex.message];return;end
  pauseLive();
  if ~isequal(candidate.ServoController,scenario.ServoController)||max(1,numel(candidate.Controller.Denominator)-1)~=max(1,numel(scenario.Controller.Denominator)-1)||candidate.GoalMode~=scenario.GoalMode||~isequal(candidate.Goal,scenario.Goal)||candidate.Amplitude~=scenario.Amplitude||candidate.Period~=scenario.Period,stopEngine();end
  scenario=candidate;pathLocal=referencePath();
  controllerFields(1).String=mat2str(scenario.Controller.Numerator,10);controllerFields(2).String=mat2str(scenario.Controller.Denominator,10);
  controllerFields(3).String=mat2str(scenario.ServoController.Numerator,10);controllerFields(4).String=mat2str(scenario.ServoController.Denominator,10);
  reset();startLive();runButton.BackgroundColor=normal;
 end
 function changed(varargin)
  applyFieldEnables();runButton.BackgroundColor=[.78 .94 .78];status.String='Settings changed.';
 end
 function applyFieldEnables
  % Scenarios have fixed reference settings.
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
  status.String=sprintf('Push: %.4f N (arrow length %.4f m).',forcePerMeter*norm(dragDelta),norm(dragDelta));
  drawnow limitrate;
 end
 function mouseRelease(~,event)
  if ~dragging,return;end
  mouseMove([],event);dragging=false;arrow.Visible='off';
  if norm(dragDelta)>1e-4,push(forcePerMeter*dragDelta,.08);else,status.String='';end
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
  end
  updateReadout();
  if dragging,set(arrow,'XData',center(1),'YData',center(2),'ZData',center(3));end
  if state(13)==0,status.String='Simulation stopped: ball fell off the plate.';end
  % The timer yields to input after releasing its busy guard.
  if ~busy,drawnow limitrate;end
 end
 function updateReadout
  if closing||~isgraphics(readout),return;end
  if completed,label='ENDED';elseif running,label='LIVE';else,label='PAUSED';end
  readout.String=sprintf('%s t = %.2f s | Voltage X %+.3f V, Y %+.3f V\nError X %+.5f m, Y %+.5f m | Push X %+.4f N, Y %+.4f N',label,t,state(6:9),state(14:15));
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
oldFont=get(0,'DefaultUicontrolFontSize');
fontCleanup=onCleanup(@()set(0,'DefaultUicontrolFontSize',oldFont)); %#ok<NASGU>
set(0,'DefaultUicontrolFontSize',16);
% Select task FIRST; apply all settings atomically after validation.
ws=get_param(mdl,'ModelWorkspace');controller=struct('Numerator',ws.getVariable('studentControllerNumerator'), ...
 'Denominator',ws.getVariable('studentControllerDenominator'));
goal=ws.getVariable('studentGoal');initial=ws.getVariable('studentInitial');
servo=struct('Numerator',ws.getVariable('studentServoNumerator'),'Denominator',ws.getVariable('studentServoDenominator'));
mode=ws.getVariable('studentGoalMode');amp=ws.getVariable('studentGoalAmplitude');period=ws.getVariable('studentGoalPeriod');
if ws.getVariable('studentPromptEnabled') && ~strcmp(get_param(mdl,'SimulationStatus'),'updating')
 [selection,ok]=listdlg('PromptString','Select the goal for this simulation:', ...
  'SelectionMode','single','ListString',{'Static','Circle','Diagonal'}, ...
  'InitialValue',mode,'ListSize',[420 140],'Name','Choose simulation goal');
 if ~ok,error('BallBalancer:Cancelled','Simulation cancelled; no settings were applied.');end
 mode=selection;
 servo=askController(struct('Numerator',0,'Denominator',1),'Servo Controller');
 controller=askController(struct('Numerator',0,'Denominator',1),'Ball Balancer Controller');

end
fixed=fixedScenario(struct('GoalMode',mode));goal=fixed.Goal;amp=fixed.Amplitude;period=fixed.Period;initial(4:6)=0;
ball_balancer_validate_goal(mode,goal,amp,period);
controller=validateController(controller);
validateattributes(goal,{'numeric'},{'real','finite','size',[1 2]});
validateattributes(initial,{'numeric'},{'real','finite','size',[1 6]});
assert(all(abs(goal)<=.1175)&&all(abs(initial(1:2))<=.1175)&&initial(3)>=0&&initial(3)<=.2, ...
 'BallBalancer:Scenario','Goal/initial XY must fit the ball on the plate; clearance must be 0 to 0.2 m.');
assignin(ws,'studentGoalMode',mode);assignin(ws,'studentGoalAmplitude',amp);assignin(ws,'studentGoalPeriod',period);
if ws.getVariable('studentPromptEnabled')
 assignin(ws,'studentServoNumerator',servo.Numerator);assignin(ws,'studentServoDenominator',servo.Denominator);
 assignin(ws,'studentControllerNumerator',controller.Numerator);assignin(ws,'studentControllerDenominator',controller.Denominator);
else
 assignController(ws,controller);assignServo(ws,servo);
end
assignin(ws,'studentGoal',goal);assignin(ws,'studentInitial',initial);
fprintf('\nShared controller C(s): numerator %s / denominator %s\n',mat2str(controller.Numerator),mat2str(controller.Denominator));
fprintf('Goal = [%.5f %.5f] m\n',goal);
fprintf('Initial [x y clearance vx vy vz] = [%g %g %g %g %g %g] in SI units\n',initial);
end
function ball_balancer_validate_goal(mode,center,amplitude,period)
validateattributes(mode,{'numeric'},{'scalar','integer','>=',1,'<=',3});
validateattributes(center,{'numeric'},{'real','finite','size',[1 2]});
validateattributes(amplitude,{'numeric'},{'real','finite','scalar','nonnegative'});
validateattributes(period,{'numeric'},{'real','finite','scalar','positive'});
margin=0;if mode~=1,margin=amplitude;assert(amplitude>0,'BallBalancer:Scenario','Moving goals require a positive radius or half-span.');end
assert(all(abs(center)+margin<=.1175+1e-12),'BallBalancer:Scenario', ...
 'The entire goal path must fit within +/-0.1175 m. Reduce its radius/half-span or move its centre.');
end



function xy=ball_balancer_goal(t,scenario)
% Plate-centred goal positions, one [x y] row per simulation time (SI units).
t=t(:);xy=repmat(scenario.Goal,numel(t),1);
if ~isfield(scenario,'GoalMode')||scenario.GoalMode==1,return;end
phase=2*pi*t/scenario.Period;
if scenario.GoalMode==2,xy=xy+scenario.Amplitude*[cos(phase) sin(phase)];
elseif scenario.GoalMode==3
 distance=scenario.Amplitude/sqrt(2)*abs(sin(4*pi*t/scenario.Period));
 xy=xy+[distance.*(2*(cos(phase)>=0)-1) distance.*(2*(sin(phase)>=0)-1)];
else,error('BallBalancer:Scenario','Unknown goal mode.');end
end

function controller=askController(controller,title)
defaults={mat2str(controller.Numerator),mat2str(controller.Denominator)};
while true
 answer=controllerDialog(title,defaults);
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
 'BallBalancer:Controller','Invalid numeric coefficients.');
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
first=find(d~=0,1);if isempty(first),d=0;else,d=d(first:end);end
first=find(n~=0,1);if isempty(first),n=0;else,n=n(first:end);end
controller=struct('Numerator',n,'Denominator',d);
end

function [A,B,C,D]=controllerRealization(controller)
% Separate feedthrough keeps zero/nonzero numerators tunable in Fast Restart.
a=controller.Denominator;b=controller.Numerator;
% Realization happens only when a run is attempted, never during input setup.
assert(any(a~=0),'BallBalancer:Simulation','Cannot realize a transfer function with a zero denominator.');
assert(numel(b)<=numel(a),'BallBalancer:Simulation','The simulation engine cannot realize an improper transfer function.');
b=b/a(1);a=a/a(1);n=numel(a)-1;
assert(all(isfinite([a b])),'BallBalancer:Simulation','Controller normalization overflowed.');
b=[zeros(1,numel(a)-numel(b)) b];D=b(1);
if n==0,A=-1;B=0;C=0;return;end
A=[-a(2:end);eye(n-1) zeros(n-1,1)];B=[1;zeros(n-1,1)];C=b(2:end)-D*a(2:end);
assert(all(isfinite([A(:);B(:);C(:);D])),'BallBalancer:Controller','Controller realization overflowed.');
end

function assignController(ws,controller)
[A,B,C,D]=controllerRealization(controller);
assignin(ws,'studentControllerNumerator',controller.Numerator);assignin(ws,'studentControllerDenominator',controller.Denominator);
assignin(ws,'studentControllerA',A);assignin(ws,'studentControllerB',B);assignin(ws,'studentControllerC',C);assignin(ws,'studentControllerD',D);
end

function assignServo(ws,controller)
[A,B,C,D]=controllerRealization(controller);
assignin(ws,'studentServoNumerator',controller.Numerator);assignin(ws,'studentServoDenominator',controller.Denominator);
assignin(ws,'studentServoA',A);assignin(ws,'studentServoB',B);assignin(ws,'studentServoC',C);assignin(ws,'studentServoD',D);
end

function scenario=fixedScenario(scenario)
scenario.Goal=[0 0];scenario.Period=10;scenario.Amplitude=.085;
if scenario.GoalMode==1,scenario.Amplitude=0;end
end

function answer=controllerDialog(title,defaults)
d=dialog('Name',title,'Position',[100 100 470 245],'WindowStyle','modal','UserData',[]);
movegui(d,'center');
labels={'Numerator coefficients','Denominator coefficients'};
entries=gobjects(1,2);
for k=1:2
 y=195-(k-1)*80;
 uicontrol(d,'Style','text','String',labels{k},'Position',[20 y 430 28], ...
  'FontSize',16,'HorizontalAlignment','left');
 entries(k)=uicontrol(d,'Style','edit','String',defaults{k},'Position',[20 y-33 430 30], ...
  'FontSize',16,'BackgroundColor','white','HorizontalAlignment','left');
end
uicontrol(d,'Style','pushbutton','String','OK','Position',[245 15 95 32], ...
 'FontSize',16,'Callback',@(~,~)acceptControllerDialog(d,entries));
uicontrol(d,'Style','pushbutton','String','Cancel','Position',[355 15 95 32], ...
 'FontSize',16,'Callback',@(~,~)delete(d));
uiwait(d);answer=[];
if isgraphics(d),answer=d.UserData;delete(d);end
end

function acceptControllerDialog(d,entries)
d.UserData={entries(1).String,entries(2).String};uiresume(d);
end

function initial=randomInitial
% Keep the entire ball within the plate's usable starting region.
initial=[.2*rand(1,2)-.1 .02 0 0 0];
end

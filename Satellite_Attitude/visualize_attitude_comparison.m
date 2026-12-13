function fig = visualize_attitude_comparison(meshFile, options)
%VISUALIZE_ATTITUDE_COMPARISON Compare baseline and tuned spacecraft pointing.
%   visualize_attitude_comparison opens the 6 V LQI comparison with a
%   placeholder satellite. Pass a Fusion STL file to display its geometry,
%   or use Load STL in the viewer after the runs finish.
%
%   visualize_attitude_comparison("satellite.stl")
%   visualize_attitude_comparison("satellite.stl",MeshToBody=eye(3))
%
%   MeshToBody maps CAD directions into the simulation body frame.
%   MeshOrigin sets the rotation center in STL coordinates. Its default is
%   the mesh bounding-box center. The geometry is scaled for display.

    arguments
        meshFile (1,1) string = ""
        options.MeshToBody (3,3) double = eye(3)
        options.MeshOrigin (1,3) double = [NaN NaN NaN]
        options.Visible (1,1) string {mustBeMember(options.Visible,["on","off"])} = "on"
    end

    meshToBody = options.MeshToBody;
    assert(all(isfinite(meshToBody(:))) && ...
        norm(meshToBody.'*meshToBody-eye(3),'fro')<1e-8 && det(meshToBody)>0, ...
        'MeshToBody must be a proper rotation from CAD axes to body axes.');
    assert(all(isnan(options.MeshOrigin)) || all(isfinite(options.MeshOrigin)), ...
        'MeshOrigin must have three finite STL coordinates.');
    mesh = satelliteMesh(meshFile,meshToBody,options.MeshOrigin);

    [~,design,tuned] = outer_pd_gains('LQI',6,'Balanced');
    [~,~,baselineOuter] = attitude_setup(design.ControllerName,'attitude_step', ...
        design.MotorVoltage_V,design.GainProfile);
    tuned.MakePlots = false;
    baseline = tuned;
    baseline.Outer = baselineOuter;

    fprintf('Running the baseline and tuned LQI attitude replays.\n');
    baselineResult = test_attitude_simple(baseline);
    tunedResult = test_attitude_simple(tuned);
    runs = [attitudeRun(baselineResult),attitudeRun(tunedResult)];
    duration = min(arrayfun(@(r) r.time(end)-r.cfg.StepTime,runs));
    sampleTimes = linspace(0,duration,ceil(duration/0.05)+1).';
    traces = [sampleRun(runs(1),sampleTimes),sampleRun(runs(2),sampleTimes)];

    background = [0.94 0.96 0.98];
    ink = [0.12 0.22 0.31];
    muted = [0.31 0.39 0.47];
    fig = uifigure('Name','Satellite attitude comparison','Position',[180 120 1120 700], ...
        'Color',background,'Visible',options.Visible);
    layout = uigridlayout(fig,[3 1],'RowHeight',{51,'1x',62}, ...
        'Padding',[18 14 18 14],'RowSpacing',12,'BackgroundColor',background);

    header = uigridlayout(layout,[2 1],'RowHeight',{27,20},'RowSpacing',2, ...
        'Padding',[2 0 2 0],'BackgroundColor',background);
    uilabel(header,'Text','Satellite attitude playback','FontSize',22, ...
        'FontWeight','bold','FontColor',ink);
    rotation = design.Replay.TargetRotation_deg;
    uilabel(header,'Text',sprintf('%g V %s %s    [%g, %g, %g] deg rotation vector', ...
        design.MotorVoltage_V,design.ControllerName,design.GainProfile,rotation), ...
        'FontSize',13,'FontColor',muted);

    views = uigridlayout(layout,[1 2],'Padding',[0 0 0 0], ...
        'ColumnSpacing',12,'BackgroundColor',background);
    target = bodyRotation(runs(1).cfg.qTarget)*[1;0;0];
    panels = [makePanel(views,'Baseline PD','baseline',target,traces(1),ink,muted), ...
        makePanel(views,'Tuned PD','tuned',target,traces(2),ink,muted)];
    objects = gobjects(1,2);

    controls = uigridlayout(layout,[2 4],'RowHeight',{20,29}, ...
        'ColumnWidth',{86,'1x',94,112},'ColumnSpacing',14,'RowSpacing',4, ...
        'Padding',[2 0 2 0],'BackgroundColor',background);
    timeLabel = uilabel(controls,'FontColor',ink,'FontWeight','bold','Tag','playbackTime');
    timeLabel.Layout.Row = 1;
    timeLabel.Layout.Column = [1 2];
    meshLabel = uilabel(controls,'HorizontalAlignment','right','FontColor',muted, ...
        'Interpreter','none','Tag','meshName');
    meshLabel.Layout.Row = 1;
    meshLabel.Layout.Column = [3 4];

    play = uibutton(controls,'Text','Play','ButtonPushedFcn',@togglePlayback,'Tag','playback');
    play.Layout.Row = 2; play.Layout.Column = 1;
    slider = uislider(controls,'Limits',[0 duration],'ValueChangingFcn',@seek, ...
        'ValueChangedFcn',@seek,'Tag','timeline','MajorTicks',0:60:duration,'MinorTicks',[]);
    slider.Layout.Row = 2; slider.Layout.Column = 2;
    speed = uidropdown(controls,'Items',{'1x','5x','10x','20x'}, ...
        'ItemsData',[1 5 10 20],'Value',10,'ValueChangedFcn',@resetClock);
    speed.Layout.Row = 2; speed.Layout.Column = 3;
    loadButton = uibutton(controls,'Text','Load STL','ButtonPushedFcn',@chooseMesh);
    loadButton.Layout.Row = 2; loadButton.Layout.Column = 4;

    playback = timer('Name','Satellite attitude playback','ExecutionMode','fixedRate', ...
        'Period',0.04,'BusyMode','drop','TimerFcn',@advance);
    fig.DeleteFcn = @stopTimer;
    wallClock = tic;
    startTime = 0;
    displayMesh(mesh);
    render(0);

    function displayMesh(newMesh)
        for i = 1:numel(panels)
            if isgraphics(objects(i)), delete(objects(i)); end
            objects(i) = patch('Parent',panels(i).Body,'Faces',newMesh.Faces, ...
                'Vertices',newMesh.Vertices,'FaceVertexCData',newMesh.Colors, ...
                'FaceColor','flat','EdgeColor','none','FaceLighting','gouraud', ...
                'AmbientStrength',0.48,'DiffuseStrength',0.58,'Tag','satelliteMesh');
        end
        meshLabel.Text = newMesh.Label;
        meshLabel.Tooltip = newMesh.Label;
    end

    function render(elapsed)
        frame = 1+round(elapsed/duration*(numel(sampleTimes)-1));
        timeLabel.Text = sprintf('Elapsed from command   %.1f / %.1f s',elapsed,duration);
        for i = 1:numel(panels)
            trace = traces(i);
            rotation = bodyRotation(trace.q(frame,:));
            matrix = eye(4);
            matrix(1:3,1:3) = rotation;
            panels(i).Body.Matrix = matrix;
            for axis = 1:3
                panels(i).AxisLabels(axis).Position = 1.22*rotation(:,axis).';
            end

            phase = 'Slewing';
            if isfinite(trace.Pointing) && elapsed>=trace.Pointing, phase = 'Spinning down'; end
            if isfinite(trace.Completion) && elapsed>=trace.Completion, phase = 'Complete'; end
            panels(i).Status.Text = sprintf('%s    Error %.3f deg    Fastest wheel %.1f rpm', ...
                phase,trace.error_deg(frame),trace.maxWheel_rpm(frame));
        end
    end

    function seek(~,event)
        pausePlayback();
        render(event.Value);
    end

    function resetClock(~,~)
        startTime = slider.Value;
        wallClock = tic;
    end

    function togglePlayback(~,~)
        if strcmp(playback.Running,'on')
            pausePlayback();
            return
        end
        if slider.Value>=duration, slider.Value = 0; end
        resetClock([],[]);
        play.Text = 'Pause';
        start(playback);
    end

    function advance(~,~)
        elapsed = min(duration,startTime+speed.Value*toc(wallClock));
        slider.Value = elapsed;
        render(elapsed);
        if elapsed>=duration, pausePlayback(); end
    end

    function pausePlayback()
        if strcmp(playback.Running,'on'), stop(playback); end
        play.Text = 'Play';
    end

    function chooseMesh(~,~)
        pausePlayback();
        [name,folder] = uigetfile('*.stl','Select a satellite STL');
        if isequal(name,0), return; end
        try
            newMesh = satelliteMesh(string(fullfile(folder,name)),meshToBody,options.MeshOrigin);
            displayMesh(newMesh);
        catch exception
            uialert(fig,exception.message,'Could not load STL');
        end
    end

    function stopTimer(~,~)
        if isvalid(playback)
            stop(playback);
            delete(playback);
        end
    end
end

function run = attitudeRun(result)
    isAttitude = cellfun(@(r) strcmp(r.Scenario,'attitude_step'),result.Runs);
    assert(nnz(isAttitude)==1,'Expected one attitude maneuver in each replay.');
    run = result.Runs{find(isAttitude,1)};
end

function trace = sampleRun(run,t)
    elapsed = run.time-run.cfg.StepTime;
    q = run.q./vecnorm(run.q,2,2);
    % Keep consecutive quaternion signs consistent before interpolation.
    signChange = sum(q(1:end-1,:).*q(2:end,:),2)<0;
    q = q.*[1;cumprod(1-2*signChange)];
    trace.q = interp1(elapsed,q,t);
    trace.q = trace.q./vecnorm(trace.q,2,2);
    target = run.cfg.qTarget(:).'/norm(run.cfg.qTarget);
    target = target.*(1-2*(trace.q*target.'<0));
    trace.error_deg = 4*atan2d(vecnorm(trace.q-target,2,2),vecnorm(trace.q+target,2,2));
    wheel = interp1(elapsed,run.wheel_speed,t);
    trace.maxWheel_rpm = max(abs(wheel),[],2)*60/(2*pi);
    trace.Pointing = run.PointingSettled_s;
    trace.Completion = run.ManeuverCompletion_s;
end

function R = bodyRotation(q)
    % Scalar-first Hamilton orientation from body axes to inertial axes.
    q = q(:)/norm(q);
    x = q(2); y = q(3); z = q(4);
    skew = [0 -z y;z 0 -x;-y x 0];
    R = eye(3)+2*(q(1)*skew+skew*skew);
end

function panel = makePanel(parent,titleText,tag,target,trace,ink,muted)
    box = uipanel(parent,'Title',titleText,'FontWeight','bold','FontSize',15, ...
        'ForegroundColor',ink,'BackgroundColor','w');
    layout = uigridlayout(box,[3 1],'RowHeight',{'1x',21,23},'RowSpacing',4, ...
        'Padding',[12 4 12 9],'BackgroundColor','w');
    ax = uiaxes(layout,'Color','w','Tag',[tag 'Axes']);
    hold(ax,'on');
    axis(ax,[-1.55 1.55 -1.55 1.55 -1.55 1.55]);
    daspect(ax,[1 1 1]);
    view(ax,38,23);
    axis(ax,'off');
    disableDefaultInteractivity(ax);
    ax.Toolbar.Visible = 'off';
    camlight(ax,'headlight');

    panel.Body = hgtransform('Parent',ax,'Tag',[tag 'Body']);
    colors = [0.73 0.23 0.26;0.14 0.50 0.30;0.18 0.39 0.72];
    labels = {'+X','+Y','+Z'};
    panel.AxisLabels = gobjects(1,3);
    basis = 1.13*eye(3);
    for i = 1:3
        axisLine(panel.Body,basis(:,i),colors(i,:),'-');
        panel.AxisLabels(i) = text(ax,0,0,0,labels{i}, ...
            'Color',colors(i,:),'FontWeight','bold','FontSize',10);
    end
    gold = [0.69 0.38 0.07];
    tip = 1.45*target;
    axisLine(ax,tip,gold,'--');
    text(ax,tip(1),tip(2),tip(3),'Target +X','Color',gold, ...
        'FontSize',10,'FontWeight','bold','VerticalAlignment','bottom');

    panel.Status = uilabel(layout,'FontSize',13,'FontColor',ink,'Tag',[tag 'Status']);
    uilabel(layout,'Text',sprintf('Pointing settled %s    Maneuver complete %s', ...
        timeText(trace.Pointing),timeText(trace.Completion)), ...
        'FontSize',12,'FontColor',muted);
end

function axisLine(parent,tip,color,style)
    line('Parent',parent,'XData',[0 tip(1)],'YData',[0 tip(2)],'ZData',[0 tip(3)], ...
        'LineStyle',style,'Color',color,'LineWidth',1.75);
    line('Parent',parent,'XData',tip(1),'YData',tip(2),'ZData',tip(3), ...
        'LineStyle','none','Marker','.','MarkerSize',14,'Color',color);
end

function label = timeText(time)
    label = 'pending';
    if isfinite(time), label = sprintf('%.2f s',time); end
end

function mesh = satelliteMesh(filename,meshToBody,origin)
    if strlength(filename)==0
        mesh = placeholderMesh();
        return
    end
    [~,name,ext] = fileparts(filename);
    assert(strcmpi(ext,'.stl') && isfile(filename),'Select an existing STL file exported from Fusion.');
    triangles = stlread(filename);
    vertices = triangles.Points;
    assert(~isempty(triangles.ConnectivityList) && all(isfinite(vertices(:))), ...
        'The STL does not contain a finite triangle mesh.');
    if all(isnan(origin)), origin = (min(vertices)+max(vertices))/2; end
    vertices = (vertices-origin)*meshToBody.';
    radius = max(vecnorm(vertices,2,2));
    assert(isfinite(radius) && radius>0,'The STL mesh has no extent around the chosen origin.');
    faces = triangles.ConnectivityList;
    mesh = struct('Faces',faces,'Vertices',0.93*vertices/radius, ...
        'Colors',repmat([0.42 0.54 0.65],size(faces,1),1),'Label',name+ext);
end

function mesh = placeholderMesh()
    % Three simple boxes give the placeholder a recognizable body frame.
    corners = [-1 -1 -1;1 -1 -1;1 1 -1;-1 1 -1;-1 -1 1;1 -1 1;1 1 1;-1 1 1];
    faces = [1 4 3 2;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
    vertices = [corners.*[0.41 0.32 0.34]; ...
        corners.*[0.23 0.24 0.035]+[0 -0.56 0]; ...
        corners.*[0.23 0.24 0.035]+[0 0.56 0]];
    colors = [0.51 0.62 0.70;0.15 0.30 0.48;0.15 0.30 0.48];
    mesh = struct('Faces',[faces;faces+8;faces+16],'Vertices',vertices, ...
        'Colors',repelem(colors,6,1),'Label','Placeholder satellite');
end

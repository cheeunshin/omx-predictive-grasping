function omx_turntable_demo
% OMX_TURNTABLE_DEMO Windows MATLAB turntable prediction UI.
% Run: omx_turntable_demo  (all files must be in the current folder/path)
% Target: MATLAB R2020b or newer, base MATLAB only. No robot connection.

cfg = omx_predict_core('defaults');
s = omx_predict_core('init', cfg);
running = false;
inTick = false;
results = struct([]);
names = {'M0 Last observation','M1 Linear regression','M2 Alpha-beta','M3 Kalman'};
colors = [0.48 0.50 0.54; 0.10 0.40 0.85; 0.05 0.60 0.40; 0.87 0.20 0.22];
bg = [0.97 0.98 0.99];
fontName = 'Malgun Gothic';

fig = figure('Name','OMX 회전판 미래 위치 예측 v1', 'NumberTitle','off', ...
    'Color',bg, 'Units','pixels', 'Position',[80 60 1320 820], ...
    'MenuBar','none', 'ToolBar','none', 'CloseRequestFcn',@closeApp);
set(fig,'DefaultAxesFontName',fontName,'DefaultTextFontName',fontName);
label([.04 .945 .88 .035], '회전판 위 사각 물체의 미래 위치 예측', 18, true);
label([.04 .905 .57 .030], ...
    '관측 후 예측 고정 → 미래 시각까지 회전 → 정지하고 위치 비교', 10, false);
modeBox = uicontrol(fig,'Style','popupmenu','Units','normalized', ...
    'Position',[.63 .905 .17 .035], 'String',{'일정 속도','완만한 속도 변화'}, ...
    'FontName',fontName,'FontSize',10, 'BackgroundColor','white');
applyButton = button([.82 .905 .14 .035], '설정 적용 / 초기화', @applyConfig);

ax = axes('Parent',fig,'Units','normalized','Position',[.055 .355 .49 .49]);
hold(ax,'on'); axis(ax,'equal'); grid(ax,'on');
xlabel(ax,'X (mm)'); ylabel(ax,'Y (mm)');
set(ax,'Color','white','Box','on','FontSize',10);
tt = linspace(0,2*pi,200);
patch(ax,cfg.diskRadius*cos(tt),cfg.diskRadius*sin(tt),[.94 .95 .96], ...
    'EdgeColor',[.72 .76 .80],'LineWidth',1.2,'HandleVisibility','off');
plot(ax,cfg.radius*cos(tt),cfg.radius*sin(tt),'--','Color',[.73 .77 .81], ...
    'HandleVisibility','off');
plot(ax,0,0,'+','Color',[.3 .35 .4],'HandleVisibility','off');
spokes = gobjects(4,1);
for k=1:4
    spokes(k)=plot(ax,[0 0],[0 0],'-','Color',[.82 .85 .88], ...
        'LineWidth',1.2,'HandleVisibility','off');
end
obsPlot=plot(ax,NaN,NaN,'.','Color',[.65 .67 .70], ...
    'MarkerSize',7,'HandleVisibility','off');
actualPatch=patch(ax,NaN(4,1),NaN(4,1),[.16 .18 .22], ...
    'EdgeColor',[.05 .06 .08],'LineWidth',1.7,'DisplayName','실제 물체');
predPatch=gobjects(4,1); predMark=gobjects(4,1); errLine=gobjects(4,1);
for k=1:4
    predPatch(k)=patch(ax,NaN(4,1),NaN(4,1),colors(k,:), ...
        'FaceColor','none','EdgeColor',colors(k,:),'LineWidth',1.9, ...
        'LineStyle','--','DisplayName',names{k});
    predMark(k)=plot(ax,NaN,NaN,'x','Color',colors(k,:),'LineWidth',1.7, ...
        'MarkerSize',9,'HandleVisibility','off');
    errLine(k)=plot(ax,NaN,NaN,':','Color',colors(k,:),'LineWidth',1.3, ...
        'HandleVisibility','off');
end
legend(ax,[actualPatch;predPatch], 'Location','southoutside', ...
    'Interpreter','none','FontSize',8,'NumColumns',2);
xlim(ax,[-140 140]); ylim(ax,[-140 140]);
title(ax,'실제 물체는 검정 / 예측 위치는 색 테두리');

label([.59 .85 .36 .03],'같은 미래 시각의 예측 위치와 실제 오차',12,true);
dataTable=uitable(fig,'Units','normalized','Position',[.59 .665 .36 .18], ...
    'ColumnName',{'방법','예측 X mm','예측 Y mm','오차 mm'}, ...
    'ColumnWidth',{150 85 85 85},'RowName',[], ...
    'FontName',fontName,'FontSize',10,'Data',emptyRows());
timingLabel=label([.59 .59 .36 .065], ...
    '예측 전입니다. 시작 후 약 1.5초를 기다리세요.',10,false);
barAx=axes('Parent',fig,'Units','normalized','Position',[.635 .365 .30 .19]);
bars=bar(barAx,1:4,NaN(4,1),'FaceColor','flat');
bars.CData=colors;
set(barAx,'XTick',1:4,'XTickLabel',{'M0','M1','M2','M3'},'FontSize',10);
ylabel(barAx,'중심 위치 오차 (mm)'); title(barAx,'정지 시점에 평가');
grid(barAx,'on'); ylim(barAx,[0 10]);

startButton=button([.045 .255 .10 .05],'시작 / 재개',@startRun);
pauseButton=button([.155 .255 .09 .05],'일시정지',@pauseRun);
predictButton=button([.255 .255 .16 .05],'미래 위치 예측',@makeForecast);
continueButton=button([.425 .255 .13 .05],'다음 비교',@nextTrial);
exportButton=button([.82 .255 .14 .05],'결과 저장',@exportResults);
status=label([.59 .24 .22 .075],'준비됨',10,true);

panel=uipanel(fig,'Units','normalized','Position',[.035 .045 .93 .155], ...
    'Title','설정값을 바꾼 뒤 위의 설정 적용 / 초기화 버튼을 누르세요', ...
    'FontName',fontName,'FontSize',10,'BackgroundColor',bg);
fieldNames={'속도 mm/s','예측 시간 s','관측 잡음 mm','영상 지연 s','관측 누락 %','난수 시드'};
fieldValues={cfg.speed,cfg.horizon,cfg.noiseMM,cfg.delay,100*cfg.dropout,cfg.seed};
edits=gobjects(6,1);
for k=1:6
    x=.02+(k-1)*.163;
    uicontrol(panel,'Style','text','Units','normalized','Position',[x .57 .15 .22], ...
        'String',fieldNames{k},'HorizontalAlignment','left','BackgroundColor',bg, ...
        'FontName',fontName,'FontSize',10);
    edits(k)=uicontrol(panel,'Style','edit','Units','normalized', ...
        'Position',[x .18 .14 .33],'String',num2str(fieldValues{k}), ...
        'BackgroundColor','white','FontName',fontName,'FontSize',11);
end
label([.04 .006 .92 .025], ...
    'v1: 합성 각도 관측 · 접선 잡음의 등가 크기 · 물체 압축/파지 물리 없음 · 시뮬레이션 시간 기준',9,false);

clockTimer=timer('ExecutionMode','fixedSpacing','Period',round(1000*cfg.dt)/1000, ...
    'TimerFcn',@tick,'ErrorFcn',@timerError);
refresh();

    function h = label(pos,txt,sz,isBold)
        weight='normal';
        if isBold, weight='bold'; end
        h=uicontrol(fig,'Style','text','Units','normalized','Position',pos, ...
            'String',txt,'HorizontalAlignment','left','BackgroundColor',bg, ...
            'FontName',fontName,'FontSize',sz,'FontWeight',weight);
    end

    function h = button(pos,txt,callback)
        h=uicontrol(fig,'Style','pushbutton','Units','normalized','Position',pos, ...
            'String',txt,'FontName',fontName,'FontSize',10, ...
            'Callback',callback,'Interruptible','off','BusyAction','cancel');
    end

    function rows = emptyRows()
        rows=cell(4,4);
        for j=1:4, rows(j,:)={names{j},NaN,NaN,NaN}; end
    end

    function startRun(~,~)
        if s.frozen
            set(status,'String','비교 완료: 다음 비교를 누르세요.');
            return
        end
        running=true;
        if strcmp(clockTimer.Running,'off'), start(clockTimer); end
        refresh();
    end

    function pauseRun(~,~)
        running=false;
        if strcmp(clockTimer.Running,'on'), stop(clockTimer); end
        refresh();
    end

    function applyConfig(~,~)
        if ~isempty(s.forecast) && ~s.frozen, return; end
        pauseRun([],[]);
        try
            vals=zeros(1,6);
            for j=1:6, vals(j)=str2double(get(edits(j),'String')); end
            candidate=cfg;
            candidate.speed=vals(1); candidate.horizon=vals(2);
            candidate.noiseMM=vals(3); candidate.delay=vals(4);
            candidate.dropout=vals(5)/100; candidate.seed=vals(6);
            if get(modeBox,'Value')==1
                candidate.mode='steady';
            else
                candidate.mode='varying';
            end
            newState=omx_predict_core('init',candidate);
            cfg=candidate; s=newState; results=struct([]);
            set(dataTable,'Data',emptyRows()); set(bars,'YData',NaN(4,1));
            ylim(barAx,[0 10]);
            set(timingLabel,'String','설정 적용됨. 시작 후 관측을 모으세요.');
            refresh();
        catch exception
            errordlg(exception.message,'설정 오류','modal');
        end
    end

    function makeForecast(~,~)
        try
            s=omx_predict_core('arm',s);
            startRun([],[]);
        catch exception
            set(status,'String',sprintf('관측 대기: %s',exception.message));
            return
        end
        refresh();
    end

    function nextTrial(~,~)
        if ~s.frozen, return; end
        s=omx_predict_core('continue',s);
        set(dataTable,'Data',emptyRows()); set(bars,'YData',NaN(4,1));
        ylim(barAx,[0 10]);
        startRun([],[]);
    end

    function tick(~,~)
        if inTick || ~running || ~isgraphics(fig), return; end
        inTick=true;
        try
            wasFrozen=s.frozen;
            s=omx_predict_core('step',s);
            if s.frozen && ~wasFrozen
                item=struct('cfg',cfg,'forecast',s.forecast,'result',s.result, ...
                    'observations',s.obs);
                if isempty(results), results=item; else, results(end+1)=item; end
                running=false;
                stop(clockTimer);
            end
            refresh();
        catch exception
            running=false;
            stop(clockTimer);
            set(status,'String',['실행 오류: ' exception.message]);
            warning('OMX:SimulationError','%s',getReport(exception,'basic'));
        end
        inTick=false;
    end

    function refresh()
        if ~isgraphics(fig), return; end
        tr=omx_predict_core('truth',cfg,s.t);
        points=omx_predict_core('square',tr.xy,tr.yaw,cfg.side);
        set(actualPatch,'XData',points(:,1),'YData',points(:,2));
        for j=1:4
            angle=tr.theta+(j-1)*pi/2;
            set(spokes(j),'XData',[.84 .96]*cfg.diskRadius*cos(angle), ...
                'YData',[.84 .96]*cfg.diskRadius*sin(angle));
        end
        if ~isempty(s.obs)
            use=s.obs(:,1)>=s.t-1.5;
            set(obsPlot,'XData',cfg.radius*cos(s.obs(use,2)), ...
                'YData',cfg.radius*sin(s.obs(use,2)));
        else
            set(obsPlot,'XData',NaN,'YData',NaN);
        end
        if isempty(s.forecast)
            for j=1:4
                set(predPatch(j),'XData',NaN(4,1),'YData',NaN(4,1));
                set(predMark(j),'XData',NaN,'YData',NaN);
                set(errLine(j),'XData',NaN,'YData',NaN);
            end
            set(timingLabel,'String',sprintf( ...
                '현재 시각 %.3f s / 유효 관측 %d개\n예측 시간 %.2f s / 설정 지연 %.2f s', ...
                s.t,s.nObs,cfg.horizon,cfg.delay));
        else
            f=s.forecast; rows=emptyRows();
            for j=1:4
                points=omx_predict_core('square',f.xy(j,:),f.yaw(j),cfg.side);
                set(predPatch(j),'XData',points(:,1),'YData',points(:,2));
                set(predMark(j),'XData',f.xy(j,1),'YData',f.xy(j,2));
                rows{j,2}=round(f.xy(j,1)*100)/100;
                rows{j,3}=round(f.xy(j,2)*100)/100;
                if s.frozen
                    set(errLine(j),'XData',[f.xy(j,1) tr.xy(1)], ...
                        'YData',[f.xy(j,2) tr.xy(2)]);
                    rows{j,4}=round(s.result.errorMM(j)*1000)/1000;
                end
            end
            set(dataTable,'Data',rows);
            set(timingLabel,'String',sprintf( ...
                '예측 고정 %.3f s → 비교 %.3f s\n관측 나이 포함 유효 예측 구간 %.3f s', ...
                f.armTime,f.targetTime,f.effectiveHorizon));
        end
        if s.frozen
            set(bars,'YData',s.result.errorMM);
            ylim(barAx,[0 max(1,1.25*max(s.result.errorMM))]);
            title(barAx,sprintf('정지 시각 %.3f s의 중심 오차',s.t));
            set(status,'String',sprintf('비교 완료 / 누적 %d회\n다음 비교 또는 결과 저장',numel(results)));
        elseif ~isempty(s.forecast)
            set(status,'String',sprintf('예측값 고정됨\n정지까지 %.3f s',max(0,s.forecast.targetTime-s.t)));
        elseif running
            set(status,'String',sprintf('회전 중  %.2f s\n관측이 모이면 예측을 누르세요.',s.t));
            title(barAx,'정지 시점에 평가');
        else
            set(status,'String',sprintf('정지 / 준비  %.2f s\n시작 / 재개 버튼을 누르세요.',s.t));
            title(barAx,'정지 시점에 평가');
        end
        canPredict=isempty(s.forecast) && s.filterReady && s.t>=cfg.warmup;
        set(predictButton,'Enable',onOff(canPredict));
        set(continueButton,'Enable',onOff(s.frozen));
        set(startButton,'Enable',onOff(~s.frozen));
        set(pauseButton,'Enable',onOff(running));
        set(exportButton,'Enable',onOff(~isempty(results)));
        editable=isempty(s.forecast) || s.frozen;
        set(applyButton,'Enable',onOff(editable));
        set(edits,'Enable',onOff(editable)); set(modeBox,'Enable',onOff(editable));
        drawnow limitrate nocallbacks
    end

    function exportResults(~,~)
        if isempty(results), return; end
        pauseRun([],[]);
        [filename,folder]=uiputfile('*.mat','저장 위치 선택', ...
            ['OMX_prediction_' datestr(now,'yyyymmdd_HHMMSS') '.mat']);
        if isequal(filename,0), return; end
        [~,stem]=fileparts(filename);
        matPath=fullfile(folder,[stem '.mat']);
        csvPath=fullfile(folder,[stem '.csv']);
        pngPath=fullfile(folder,[stem '.png']);
        try
            cfgAtSave=cfg;
            observationLog=s.obs;
            save(matPath,'results','cfgAtSave','observationLog');
            output=cell(4*numel(results),16);
            row=0;
            for i=1:numel(results)
                r=results(i);
                for j=1:4
                    row=row+1;
                    output(row,:)={i,names{j},r.cfg.mode,r.cfg.seed,r.cfg.speed, ...
                        r.cfg.noiseMM,r.cfg.delay,r.cfg.dropout,r.forecast.armTime, ...
                        r.forecast.targetTime,r.forecast.xy(j,1),r.forecast.xy(j,2), ...
                        r.result.actual.xy(1),r.result.actual.xy(2), ...
                        r.result.errorMM(j),r.result.angleErrorDeg(j)};
                end
            end
            columns={'Trial','Method','Mode','Seed','NominalSpeed_mm_s', ...
                'NoiseEquivalent_mm','Delay_s','DropoutFraction','ArmTime_s', ...
                'TargetTime_s','PredX_mm','PredY_mm','ActualX_mm','ActualY_mm', ...
                'CenterError_mm','OrbitAngleError_deg'};
            writetable(cell2table(output,'VariableNames',columns),csvPath);
            snapshot=getframe(fig);
            imwrite(snapshot.cdata,pngPath);
            set(status,'String',sprintf('저장 완료 / %d회\nMAT + CSV + PNG',numel(results)));
        catch exception
            errordlg(['일부 파일 저장에 실패했습니다: ' exception.message], ...
                '저장 오류','modal');
        end
    end

    function timerError(~,~)
        running=false;
        if isgraphics(status), set(status,'String','타이머 오류: 초기화 후 다시 실행하세요.'); end
    end

    function closeApp(~,~)
        running=false;
        if exist('clockTimer','var') && isvalid(clockTimer)
            stop(clockTimer); delete(clockTimer);
        end
        if isgraphics(fig), delete(fig); end
    end
end

function v=onOff(condition)
if condition, v='on'; else, v='off'; end
end

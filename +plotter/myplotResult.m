function S = myplotResult(DATAdir,cfg,MAPfile,opts)
    % 自己位置推定（CR_debug）の記録を描く
    %   DATAdir：記録のフォルダ．2 つ以上（string 配列）渡すと，それぞれの図を軸の範囲をそろえて各記録の result2 に描く
    %     （compareRuns．EKF あり・なしの比較など）
    %   MAPfile：点群地図（.pcd）．渡したときだけフィットネススコアを描く（省く・空なら描かない．無いファイルなら警告して描かない）
    %   opts（省略可．struct）：
    %     Outputdir：図の置き場所（既定 DATAdir/result．比較のときは既定で各記録の result2，渡せばその下に記録のフォルダ名ごと）
    %     TimeLim：比較のときの時間軸 [s]（既定 [0, 最も短い記録の終わりを秒で切り捨て]）
    %     Figures・Limits・Fitness：compareRuns が使う（描く図の名前・軸の範囲・求めたフィットネススコア）
    %   S：図に使った値（compareRuns が範囲を決めるのに使う）
    %   NDT の情報（/localization_debug，sensor(5)．LIDAR_pose.NDT_info．2026-11-19 より前は sensor(7) の NDT_info）：位置合わせの時間・
    %     angle_diff（受け取った周期だけ）．angle_diff は初期値と NDT の解のそれぞれの回転の大きさ（軸角の角度）の差で，2 つの姿勢の間の
    %     角度ではない（yaw が 0・±π をまたぐと小さく出る）ので，図では Rotation magnitude difference と呼ぶ
    %   フィットネススコア（fitness score）：MATLAB が受け取った点群と LIDAR_pose の組（新しい点群を受け取った周期）で，点群を地図に重ね，
    %     各点から地図の最近傍点までの距離の二乗の平均 [m^2]（PCL の getFitnessScore と同じ定義．点群の前処理も pcl_localization と同じ）．
    %     推移（fitness_score），ヒストグラム（fitness_score_hist），最大の組の点群地図と点群（fitness_score_max_scan．動画の 1 コマと同じ描き方）
    %   Plant（Matching，sensor(5)）：後輪間中心の姿勢（周期ごと．最新の /tf map → base（ekf_localizer の一番新しい刻み．今より 20〜40 ms 先の予測）．
    %     2026-11-19〜11-26 の記録は今の ROS の時刻の TF（引けなければ最新），2026-11-13 までは最新の TF）．
    %     2026-10-26 の 62 より前の記録は /ekf_pose（LiDAR の姿勢），68 より前は /localization/base_pose
    %   LIDAR_pose（sensor(5)）：点群の stamp の時刻の LiDAR の姿勢（新しい点群を受け取った周期だけ．横軸はその周期の時刻）．
    %     その時刻の TF が引けないときと cfg.getNewTf が true のときは最新の TF（LIDAR_pose.Stamp が点群の stamp と違う）．
    %     2026-11-26 より前の記録は，今の時刻との差がしきい値以上なら今の時刻の TF．
    %     /tf を引いた予測値（68 より前の記録は /localization/vlp16_pose の NDT で更新した直後の値）
    %   LiDAR_age：Plant.Stamp と使った点群の stamp の差（点群の古さ）．2026-11-26 から Plant.Stamp は最新の TF の stamp なので，
    %     今より 20〜40 ms 先の予測の分だけ大きく出る（2026-11-19〜11-26 の記録は今の ROS の時刻，それより前は受け取った直後の data.Now）
    %   新しい点群を受け取った周期は，点群の stamp が前の周期と違う周期
    %   Pose_XY_Yaw：Plant の x・y（右の縦軸）と yaw（左の縦軸）．Velocity：車輪のオドメトリ（Plant.odom）の速度（右）と角速度（左）
    %   NDT のフィットネススコア（ndt_fitness_score）：NDT_info.score（NDT の解での値）．地図を渡さなくても描く
    %   動作の区間（commandPhases）：MATLAB が送った指令 V（userLocal.V = [v; omega]）の符号で停止・左旋回・右旋回・直進などに分け，
    %     fitness_score・Pose_XY_Yaw・ndt_matching_time・ndt_angle_diff の背景に色で描く（凡例は図の上）．V の無い記録は描かない
    % 線は後に描くほど細くし，点線・破線は使わない．枠は 4 辺とも黒．図の大きさ・文字は computation_Time と同じ（newFigure）
    %% Settings
    % warning('off','all');
    % 読み込み
    if nargin < 2
        clear variables; close all; clc;
        tmp     = matlab.desktop.editor.getActive;
        DATAdir = cd(fileparts(tmp.Filename));

        % File  = strcat(DATAdir, '/info.mat');
        % load(File, 'cfg');
    end
    if nargin < 3
        MAPfile = "";
    end
    if nargin < 4 || isempty(opts)
        opts = struct();
    end

    DATAdir = string(DATAdir);
    if numel(DATAdir) > 1
        out = compareRuns(DATAdir, MAPfile, opts);
    else
        out = plotRun(DATAdir, MAPfile, opts);
    end
    if nargout > 0   % 出力を受けないとき（main.m など，; の無い呼び出し）に ans を表示しない
        S = out;
    end
end

function S = plotRun(DATAdir, MAPfile, opts)
    % 1 つの記録を描く．opts.Figures（既定 "all"）にある図だけ描き，opts.Limits の範囲にする．
    % opts.Fitness があればフィットネススコアを計算し直さない
    Figures = string(getOpt(opts, 'Figures', "all"));
    L = getOpt(opts, 'Limits', struct());
    Outputdir = string(getOpt(opts, 'Outputdir', strcat(DATAdir, '/result')));
    fitGiven = getOpt(opts, 'Fitness', []);
    want = @(name) any(Figures == "all") || any(Figures == name);

    File  = strcat(DATAdir, '/userLocal_tmp.mat');
    load(File, 'tmp');

    File  = strcat(DATAdir, '/userLocal.mat');
    load(File, 'userLocal');

    %% make folda
    if ~isempty(Figures)
        for sub = ["jpeg", "eps", "fig", "png", "pdf"]
            if ~isfolder(fullfile(Outputdir, sub))
                mkdir(fullfile(Outputdir, sub));
            end
        end
    end

    %% データ処理
    tmp_cat=cat(1,tmp{:,1});
    tmp_Estimator=cat(1,tmp_cat.Estimator);
    % 周期ごとの RawData はフィールドがそろわないことがある（古い記録の NDT_info）ので cell のまま扱う
    raw = {tmp_Estimator.RawData}';

    T = seconds(userLocal.Time)-seconds(userLocal.Time(1));

    % 動作の区間（指令 V から）
    P = commandPhases(userLocal, T);

    % NDT の情報（受け取った周期だけ）
    hasNdt = cellfun(@(r) ~isempty(ndtOf(r)), raw);
    tmp_NDT_info = cellfun(@ndtOf, raw(hasNdt), 'UniformOutput', false);
    tmp_NDT_info = [tmp_NDT_info{:}];
    Tn = T(hasNdt);
    ndt = struct();
    if ~isempty(tmp_NDT_info)
        ndt.downsampled_points = [tmp_NDT_info.downsampled_points]';
        ndt.matching_time = [tmp_NDT_info.matching_time]';
        ndt.convergence = [tmp_NDT_info.convergence]';
        ndt.score = [tmp_NDT_info.score]';
        ndt.angle_diff = [tmp_NDT_info.angle_diff]';
    end

    % Plant．受け取る前の周期は 0 なので除き，yaw は ±pi で折り返さないようにつなぐ．平面の位置は最初の値からの差にする
    state = [userLocal.X,userLocal.Y,userLocal.Z,...
            userLocal.Roll,userLocal.Pitch,userLocal.Yaw];
    baseAll = state;   % 地図座標系のまま（全周期．フィットネススコアが最大の組の図に使う）
    first = find(any(state(:,1:3) ~= 0, 2), 1);
    if isempty(first), first = 1; end
    Tp = T(first:end);
    state = state(first:end,:);
    state(:,6) = unwrap(state(:,6));
    origin = [state(1,1:2),0,0,0,0];
    state = state - origin;

    % 新しい点群を受け取った周期（点群の stamp が前の周期と違う）．点群の無い周期の stamp は NaN
    stampAll = cellfun(@cloudStamp, raw);
    isNewCloud = ~isnan(stampAll) & stampAll ~= fillmissing([NaN; stampAll(1:end-1)], 'previous');

    % LiDAR の姿勢（新しい点群を受け取った周期だけ．平面の位置は Plant と同じ原点）
    hasLidarPose = any(cellfun(@(r) isfield(r,'LIDAR_pose'), raw));
    isNewPair = isNewCloud & cellfun(@(r) isfield(r,'LIDAR_pose') && ~isempty(r.LIDAR_pose), raw);
    lp = cellfun(@(r) r.LIDAR_pose, raw(isNewPair), 'UniformOutput', false);
    lp = [lp{:}];
    Tl = [];
    if ~isempty(lp)
        Tl = T(isNewPair);
        lidar = [[lp.X]',[lp.Y]',[lp.Z]',[lp.Roll]',[lp.Pitch]',unwrap([lp.Yaw]')] - origin;
        % 点群の stamp（最新の TF を使った周期は lp.Stamp が点群の stamp と違う）
        stampL = stampAll(isNewPair);
    end
    if hasLidarPose
        plantName = 'Base pose (rear axle center)';
    else
        plantName = 'Plant';   % 2026-10-26 より前の記録（/ekf_pose，LiDAR の姿勢）
    end

    %% プロット
    if ~isempty(tmp_NDT_info)
        if want("ndt_matching_time")
            plotWithAverage(Tn, ndt.matching_time, 'Matching time', 'Matching Time [s]', P, L, 'MatchingTime');
            saveFigure('ndt_matching_time', Outputdir)
        end

        if want("ndt_angle_diff")
            plotWithAverage(Tn, ndt.angle_diff, 'Rotation magnitude difference', 'Angle [deg]', P, L, 'AngleDiff');
            saveFigure('ndt_angle_diff', Outputdir)
        end

        % NDT が送ったフィットネススコア（NDT の解での値．地図は要らない）
        if want("ndt_fitness_score")
            plotWithAverage(Tn, ndt.score, 'NDT fitness score', 'NDT fitness score [m$^2$]', [], L, '');
            saveFigure('ndt_fitness_score', Outputdir)
        end
    end

    % フィットネススコア（地図を渡したときだけ）
    fit = [];
    if isempty(MAPfile) || strlength(string(MAPfile)) == 0
        fprintf('myplotResult: no map, fitness score skipped\n');
    elseif ~isfile(MAPfile)
        warning('myplotResult: map not found: %s (fitness score skipped)', MAPfile);
    elseif isempty(lp)
        fprintf('myplotResult: no pair of point cloud and LIDAR_pose, fitness score skipped\n');
    else
        if numel(fitGiven) == numel(lp)
            fit = fitGiven;
        else
            fit = fitnessScore(raw(isNewPair), lp, MAPfile);
        end
        ok = ~isnan(fit);
        av = mean(fit(ok));
        [fmax, k] = max(fit);
        pairCycles = find(isNewPair);
        fprintf('myplotResult: fitness score mean %.4g m^2, max %.4g m^2 at t = %.2f s (%d pairs)\n', ...
            av, fmax, T(pairCycles(k)), nnz(ok));
        C = palette();

        % 推移（背景に動作の区間）
        if want("fitness_score")
            ax = newFigure();
            [hp, pn] = drawPhases(ax, P);
            h1 = plot(Tl(ok), fit(ok), '-', 'Color', C(1,:), 'LineWidth', 2.0);
            h2 = plot(Tl([1,end]), [av, av], '-', 'Color', C(2,:), 'LineWidth', 1.2);
            xlabel('Time [s]')
            ylabel('Fitness score [m$^2$]')
            timeLim(Tl)
            applyLim(ax, L, 'Fitness')
            placeLegend(ax, [h1, h2], {'Fitness score', sprintf('Average %.3g', av)}, hp, pn, false)
            saveFigure('fitness_score', Outputdir)
        end

        % ヒストグラム（相対度数，ビンの幅 0.002 m^2．平均は描かない）．Limits.FitnessHist があればビンの境目と横軸をその範囲にそろえる
        if want("fitness_score_hist")
            ax = newFigure();
            w = 0.002;
            style = {'Normalization', 'probability', 'FaceColor', C(1,:), 'FaceAlpha', 1, 'EdgeColor', 'k'};
            if isfield(L, 'FitnessHist') && ~isempty(L.FitnessHist)
                edges = L.FitnessHist(1) + (0:round(diff(L.FitnessHist)/w))*w;
                histogram(fit(ok), 'BinEdges', edges, style{:});
                xlim(ax, L.FitnessHist)
                if isfield(L, 'FitnessHistY') && ~isempty(L.FitnessHistY)
                    ylim(ax, L.FitnessHistY)
                end
            else
                histogram(fit(ok), 'BinWidth', w, style{:});
            end
            xlabel('Fitness score [m$^2$]')
            ylabel('Relative frequency')
            saveFigure('fitness_score_hist', Outputdir)
        end

        % 最大の組の点群地図と点群（myplotPointCloudVideo の 1 コマと同じ描き方）
        if want("fitness_score_max_scan")
            plotScanOnMap(MAPfile, raw{pairCycles(k)}.LIDAR, lp(k), baseAll, pairCycles(k), T, fmax);
            saveFigure('fitness_score_max_scan', Outputdir, 14)
        end
    end

    if want("Position")
        plotPosition(Tp, state, plantName);
        saveFigure('Position', Outputdir)
    end

    if want("Angle")
        plotAngle(Tp, state, plantName);
        saveFigure('Angle', Outputdir)
    end

    % 平面の姿勢：左の縦軸に yaw，右の縦軸に x・y（Position・Angle と同じ値．x・y は最初の値からの差）．背景に動作の区間
    if want("Pose_XY_Yaw")
        plotPlanarPose(Tp, state, plantName, P, L);
        saveFigure('Pose_XY_Yaw', Outputdir)
    end

    % 車輪のオドメトリ（Plant.odom の v・omega．実機は motor_speed，Gazebo は /wheelchair/odom）：左の縦軸に角速度，右の縦軸に速度．
    % 横軸は Plant と同じ周期から
    if want("Velocity") && ismember('odom', userLocal.Properties.VariableNames) && size(userLocal.odom, 2) >= 2
        odom = userLocal.odom(first:end, 1:2);
        plotOdometry(Tp, odom);
        saveFigure('Velocity', Outputdir)
    end

    if ~isempty(lp)
        if want("Position_LiDAR")
            plotPosition(Tl, lidar, 'LiDAR pose at the cloud stamp');
            saveFigure('Position_LiDAR', Outputdir)
        end

        if want("Angle_LiDAR")
            plotAngle(Tl, lidar, 'LiDAR pose at the cloud stamp');
            saveFigure('Angle_LiDAR', Outputdir)
        end

        % 平面の軌跡：後輪間中心と LiDAR（LiDAR は後輪間中心の周りを取付の距離で回る）
        C = palette();
        if want("Trajectory")
            newFigure();
            plot(state(:,1), state(:,2), '-', 'Color', C(1,:), 'LineWidth', 2.4);
            plot(lidar(:,1), lidar(:,2), '-', 'Color', C(2,:), 'LineWidth', 1.4);
            axis equal
            xlabel('X [m]')
            ylabel('Y [m]')
            legend(plantName, 'LiDAR pose at the cloud stamp', 'Location', 'best')
            saveFigure('Trajectory', Outputdir)
        end

        % 新しい組の間隔（点群の stamp の差）．LiDAR の周期より長いところは点群か姿勢を受け取れなかった
        if want("LiDAR_pair_interval")
            newFigure();
            plot(Tl(2:end), diff(stampL)*1e3, '-', 'Color', C(2,:), 'LineWidth', 1.6);
            xlabel('Time [s]')
            ylabel('New pair interval [ms]')   % 新しい組（点群と LiDAR の姿勢）の点群の stamp の差
            timeLim(T)
            saveFigure('LiDAR_pair_interval', Outputdir)
        end
    end

    % 点群の古さ：Plant.Stamp − 使った点群の stamp（周期ごと．新しい点群を受け取った周期は点）．
    % Plant.Stamp は Plant に使った最新の TF の stamp（今より 20〜40 ms 先の予測の刻み．真値を使うときは無い）
    plants = {tmp_Estimator.Plant}';
    age = (cellfun(@nowOf, raw, plants) - stampAll) * 1e3;
    hasAge = ~isnan(age);
    if want("LiDAR_age") && any(hasAge)
        C = palette();
        Ta = T(hasAge);
        isNew = isNewCloud(hasAge);
        age = age(hasAge);
        newFigure();
        plot(Ta, age, '-', 'Color', C(1,:), 'LineWidth', 1.6);
        plot(Ta(isNew), age(isNew), 'o', 'Color', C(2,:), 'MarkerFaceColor', C(2,:), 'MarkerSize', 3);
        xlabel('Time [s]')
        ylabel('Point cloud age [ms]')   % Plant の TF の stamp − 点群の stamp
        timeLim(T)
        legend(sprintf('Every cycle (mean %.0f ms)', mean(age)), ...
            sprintf('New point cloud received (mean %.0f ms)', mean(age(isNew))), 'Location', 'best')
        saveFigure('LiDAR_age', Outputdir)
    end

    % 図に使った値（compareRuns が範囲を決めるのに使う）
    S = struct('DATAdir', DATAdir, 'T', T, 'Tp', Tp, 'state', state, 'Tn', Tn, 'ndt', ndt, ...
        'Tl', Tl, 'fitness', fit, 'phases', P);
end

function S = compareRuns(DATAdirs, MAPfile, opts)
    % 複数の記録の図を，軸の範囲をそろえて描く（EKF あり・なしの比較など）．値（平均・ヒストグラム）は各記録の全体のままで，範囲だけそろえる．
    %   そろえるもの：時間軸（opts.TimeLim）と，fitness_score・ndt_matching_time・ndt_angle_diff の縦軸，Pose_XY_Yaw の左右の縦軸，
    %   fitness_score_hist の横軸（ビンの境目も）と縦軸．縦軸の範囲は，時間軸の中の値（と平均）をまとめて描いたときの MATLAB の自動の範囲．
    %   1 回目は値だけ求め（フィットネススコアも），範囲を決めてから 2 回目に描く（フィットネススコアは計算し直さない）
    figs = ["fitness_score", "fitness_score_hist", "Pose_XY_Yaw", "ndt_matching_time", "ndt_angle_diff"];
    DATAdirs = strip(DATAdirs, 'right', '/');
    for i = 1:numel(DATAdirs)
        S(i) = plotRun(DATAdirs(i), MAPfile, struct('Figures', strings(0))); %#ok<AGROW>
    end

    tl = getOpt(opts, 'TimeLim', []);
    if isempty(tl)
        tl = [0, floor(min(arrayfun(@(s) s.T(end), S)))];
    end
    in = @(t) t >= tl(1) & t <= tl(2);
    L.Time = tl;

    vFit = {}; vMatch = {}; vAngle = {}; vYaw = {}; vXY = {}; allFit = [];
    for i = 1:numel(S)
        s = S(i);
        if ~isempty(s.fitness)
            ok = ~isnan(s.fitness);
            vFit = [vFit, {s.fitness(ok & in(s.Tl)), mean(s.fitness(ok))}]; %#ok<AGROW>
            allFit = [allFit; s.fitness(ok)]; %#ok<AGROW>
        end
        if isfield(s.ndt, 'matching_time')
            vMatch = [vMatch, {s.ndt.matching_time(in(s.Tn)), mean(s.ndt.matching_time)}]; %#ok<AGROW>
            vAngle = [vAngle, {s.ndt.angle_diff(in(s.Tn)), mean(s.ndt.angle_diff)}]; %#ok<AGROW>
        end
        k = in(s.Tp);
        vYaw = [vYaw, {s.state(k,6)}]; %#ok<AGROW>
        vXY = [vXY, {s.state(k,1), s.state(k,2)}]; %#ok<AGROW>
    end
    L.Fitness = autoLim(vFit);
    L.MatchingTime = autoLim(vMatch);
    L.AngleDiff = autoLim(vAngle);
    L.Yaw = autoLim(vYaw);
    L.XY = autoLim(vXY);
    % ヒストグラム：横軸（ビンの境目）は全記録の最小〜最大を 0.002 m^2 の倍数に広げた範囲，縦軸（相対度数）はそのビンで数えた最大から
    w = 0.002;
    L.FitnessHist = [];
    L.FitnessHistY = [];
    if ~isempty(allFit)
        L.FitnessHist = [floor(min(allFit)/w), ceil(max(allFit)/w)]*w;
        edges = L.FitnessHist(1) + (0:round(diff(L.FitnessHist)/w))*w;
        vHist = {0};
        for i = 1:numel(S)
            if ~isempty(S(i).fitness)
                f = S(i).fitness(~isnan(S(i).fitness));
                vHist{end+1} = histcounts(f, edges, 'Normalization', 'probability'); %#ok<AGROW>
            end
        end
        L.FitnessHistY = autoLim(vHist);
    end
    fprintf(['myplotResult (compare): time [%g %g] s, fitness %s m^2, hist %s m^2 (relative frequency %s), ' ...
        'matching time %s s, angle diff %s deg, yaw %s rad, x y %s m\n'], tl, mat2str(L.Fitness, 4), mat2str(L.FitnessHist, 4), ...
        mat2str(L.FitnessHistY, 4), mat2str(L.MatchingTime, 4), mat2str(L.AngleDiff, 4), mat2str(L.Yaw, 4), mat2str(L.XY, 4));

    % 置き場所：既定は各記録の result2．opts.Outputdir があればその下に記録のフォルダ名ごと
    outRoot = string(getOpt(opts, 'Outputdir', ""));
    for i = 1:numel(S)
        if strlength(outRoot) == 0
            out = fullfile(DATAdirs(i), "result2");
        else
            [~, name] = fileparts(DATAdirs(i));
            out = fullfile(outRoot, name);
        end
        plotRun(DATAdirs(i), MAPfile, struct('Figures', figs, 'Limits', L, ...
            'Outputdir', out, 'Fitness', S(i).fitness));
        close all
        fprintf('myplotResult (compare): %s\n', out);
    end
end

function v = getOpt(opts, name, default)
    if isfield(opts, name)
        v = opts.(name);
    else
        v = default;
    end
end

function lim = autoLim(vals)
    % 値をまとめて描いたときの MATLAB の自動の縦軸の範囲（図の大きさ・文字は newFigure と同じ）．値が無ければ []
    lim = [];
    y = cellfun(@(x) x(:), vals(:), 'UniformOutput', false);
    y = vertcat(y{:});
    y = y(isfinite(y));
    if isempty(y), return; end
    f = figure('Visible', 'off', 'Units', 'inches', 'Position', [1 1 560/96 420/96]);
    ax = axes(f);
    ax.FontSize = 16;
    plot(ax, y);
    lim = ylim(ax);
    close(f);
end

function P = commandPhases(userLocal, T)
    % 指令 V（userLocal.V．MATLAB が送った cmd_vel [v; omega]）の動作の区間．周期 i〜j が同じ動作なら T(i)〜T(j+1)（最後の区間は T(end) まで）．
    % 動作：Stop（v = omega = 0），Left spin（v = 0，omega > 0），Right spin（v = 0，omega < 0），Straight（v > 0，omega = 0），
    % Reverse（v < 0，omega = 0），Turn（v・omega とも 0 でない）．V が無い記録は空
    P = struct('t0', {}, 't1', {}, 'name', {});
    if ~ismember('V', userLocal.Properties.VariableNames)
        return
    end
    n = height(userLocal);
    V = NaN(n, 2);
    for k = 1:n
        if iscell(userLocal.V)
            x = userLocal.V{k};
        else
            x = userLocal.V(k, :);
        end
        if isnumeric(x) && numel(x) >= 2
            V(k,:) = x(1:2);
        end
    end
    tol = 1e-6;
    v0 = abs(V(:,1)) <= tol;
    w0 = abs(V(:,2)) <= tol;
    name = strings(n, 1);
    name(v0 & w0) = "Stop";
    name(v0 & V(:,2) > tol) = "Left spin";
    name(v0 & V(:,2) < -tol) = "Right spin";
    name(V(:,1) > tol & w0) = "Straight";
    name(V(:,1) < -tol & w0) = "Reverse";
    name(~v0 & ~w0 & all(isfinite(V), 2)) = "Turn";
    starts = [1; find(name(2:end) ~= name(1:end-1)) + 1];
    ends = [starts(2:end) - 1; n];
    for k = 1:numel(starts)
        if name(starts(k)) == "", continue; end
        P(end+1) = struct('t0', T(starts(k)), 't1', T(min(ends(k) + 1, n)), 'name', name(starts(k))); %#ok<AGROW>
    end
end

function c = phaseColor(name)
    % 動作の区間の背景の色（dataviz の参照パレット．線の青・橙・緑と別の色相．停止は無彩色の灰）
    switch name
        case "Stop",       c = [154 154 154]/255;
        case "Left spin",  c = [106  76 226]/255;   % violet
        case "Right spin", c = [238 127 172]/255;   % magenta
        case "Straight",   c = [242 166   0]/255;   % yellow
        case "Reverse",    c = [236  70  71]/255;   % red
        otherwise,         c = [  0 138  23]/255;   % green（Turn）
    end
end

function [h, names] = drawPhases(ax, P)
    % 背景に動作の区間を描く（xregion．線の後ろ．縦軸の範囲には効かない）．凡例に入れる図形（動作ごとに最初の 1 つ）と名前を返す．
    % 左右に縦軸がある図では，左の縦軸を選んでから呼ぶ
    h = gobjects(1, 0);
    names = {};
    for k = 1:numel(P)
        r = xregion(ax, P(k).t0, P(k).t1, 'FaceColor', phaseColor(P(k).name), 'FaceAlpha', 0.2);
        if ~any(strcmp(names, P(k).name))
            h(end+1) = r; %#ok<AGROW>
            names{end+1} = char(P(k).name); %#ok<AGROW>
        end
    end
end

function applyLim(ax, L, key)
    % compareRuns がそろえた範囲：L.Time を横軸，L.(key) を縦軸に（無いものはそのまま）
    if isfield(L, 'Time') && ~isempty(L.Time)
        xlim(ax, L.Time);
    end
    if ~isempty(key) && isfield(L, key) && ~isempty(L.(key))
        ylim(ax, L.(key));
    end
end

function placeLegend(ax, handles, names, hp, pnames, dual)
    % 動作の区間があれば，線と区間をまとめた凡例を図の上（軸の外，2 行）に置く．無ければ今までどおり
    % （左右に縦軸がある図は legendAboveLines，ほかは 'best'）
    if isempty(hp)
        if dual
            legendAboveLines(ax, handles, names);
        else
            legend(ax, handles, names, 'Location', 'best');
        end
    else
        % 2 行にする．名前が長くて図の幅に収まらなければ列を減らす（文字は saveFigure と同じ 13 pt で測る）
        n = numel(handles) + numel(hp);
        lg = legend(ax, [handles, hp], [names, pnames], 'Location', 'northoutside', 'NumColumns', ceil(n/2), 'FontSize', 13);
        drawnow
        while lg.NumColumns > 1 && (lg.Position(1) < 0.01 || lg.Position(1) + lg.Position(3) > 0.99)
            lg.NumColumns = lg.NumColumns - 1;
            drawnow
        end
    end
end

function t = cloudStamp(r)
    % 点群の stamp [s]．点群が無ければ NaN
    t = NaN;
    if isfield(r,'LIDAR') && ~isempty(r.LIDAR)
        t = double(r.LIDAR.header.stamp.sec) + double(r.LIDAR.header.stamp.nanosec)*1e-9;
    end
end

function plotScanOnMap(MAPfile, cloud, L, base, cyc, T, fmax)
    % フィットネススコアが最大の組の点群地図と点群．myplotPointCloudVideo の 1 コマと同じ描き方：図 1200 × 760 px 相当，
    % 地図は 0.05 m で間引き，地図・点群とも LiDAR の高さから -1.0〜1.2 m，自己位置から X ±14・Y ±8 m．点群は LiDAR の姿勢 L で地図座標系に直す．
    % 軌跡（その周期まで）・車両中心・向きは Plant（base），緑の点は LiDAR．時刻は動画と同じ（Plant を受け取った最初の周期から）
    zRange   = [-1.0 1.2];
    mapGrid  = 0.05;
    viewHalf = [14 8];
    arrowLen = 1.5;
    C = palette();

    map = pcdownsample(pcread(MAPfile), 'gridAverage', mapGrid);
    mapPt = map.Location;
    mapPt = mapPt(mapPt(:,3) > L.Z + zRange(1) & mapPt(:,3) < L.Z + zRange(2), :);
    xyz = rosReadXYZ(cloud);
    xyz = double(xyz(all(isfinite(xyz),2), :));
    R = eul2rotm([L.Yaw, L.Pitch, L.Roll], 'ZYX');
    pt = xyz*R.' + [L.X, L.Y, L.Z];
    pt = pt(pt(:,3) > L.Z + zRange(1) & pt(:,3) < L.Z + zRange(2), :);
    frames = find(any(base(:,1:3) ~= 0, 2));
    drawn = frames(frames <= cyc);
    pose = base(cyc,:);

    fig = figure('Units', 'inches', 'Position', [1 1 1200/96 760/96], 'Color', 'w');
    ax = axes(fig, 'Position', [0.08 0.11 0.9 0.86]);
    hold(ax, 'on');
    p_map    = scatter(ax, mapPt(:,1), mapPt(:,2), 2, [0.6 0.6 0.6], 'filled');
    p_traj   = plot(ax, base(drawn,1), base(drawn,2), '-', 'Color', C(1,:), 'LineWidth', 2.0);
    p_scan   = scatter(ax, pt(:,1), pt(:,2), 4, C(2,:), 'filled');
    p_lidar  = plot(ax, L.X, L.Y, 'o', 'Color', C(3,:), 'MarkerFaceColor', C(3,:), 'MarkerSize', 7);
    p_robot  = quiver(ax, pose(1), pose(2), arrowLen*cos(pose(6)), arrowLen*sin(pose(6)), 0, ...
                      'Color', 'k', 'LineWidth', 3, 'MaxHeadSize', 2);
    p_center = plot(ax, pose(1), pose(2), 'o', 'Color', 'k', 'MarkerFaceColor', 'k', 'MarkerSize', 9);
    text(ax, 0.02, 0.96, sprintf('$t = %.2f$ s, Fitness score = %.4f m$^2$', T(cyc) - T(frames(1)), fmax), ...
        'Units', 'normalized', 'FontSize', 20, 'Interpreter', 'latex', ...
        'BackgroundColor', [1 1 1], 'EdgeColor', [0 0 0], 'VerticalAlignment', 'top');
    legend(ax, [p_map, p_scan, p_traj, p_center, p_robot, p_lidar], ...
        {'Map', 'Scan', 'Trajectory', 'Vehicle center', 'Heading', 'LiDAR'}, 'Location', 'northeast');
    set(ax, 'FontSize', 20, 'FontName', 'Times');
    xlabel(ax, '$X$ (m)', 'Interpreter', 'latex', 'FontSize', 20);
    ylabel(ax, '$Y$ (m)', 'Interpreter', 'latex', 'FontSize', 20);
    axis(ax, 'equal');
    grid(ax, 'on');
    box(ax, 'on');
    ax.XColor = 'k';
    ax.YColor = 'k';
    ax.XLim = pose(1) + [-1 1]*viewHalf(1);
    ax.YLim = pose(2) + [-1 1]*viewHalf(2);
end

function f = fitnessScore(raw, lp, MAPfile)
    % 点群を LiDAR の姿勢 lp で地図に重ねたときの，各点から地図の最近傍点までの距離の二乗の平均 [m^2]（組ごと．点が無ければ NaN）．
    % PCL の Registration::getFitnessScore（距離の上限なし）と同じ．点群の前処理は pcl_localization と同じ：0.1 m のボクセルで間引き
    % （pcdownsample の gridAverage），LiDAR からの水平距離 0.1〜100 m の点だけ．地図は間引かない（NDT にも間引かずに渡している）
    leaf = 0.1;
    rangeLim = [0.1 100];
    map = pcread(MAPfile);
    mapPt = double(map.Location);
    mapPt = mapPt(all(isfinite(mapPt),2), :);
    tree = KDTreeSearcher(mapPt);
    f = NaN(numel(lp),1);
    for k = 1:numel(lp)
        xyz = rosReadXYZ(raw{k}.LIDAR);
        xyz = double(xyz(all(isfinite(xyz),2), :));
        if isempty(xyz), continue; end
        pc = pcdownsample(pointCloud(xyz), 'gridAverage', leaf);
        xyz = double(pc.Location);
        r = hypot(xyz(:,1), xyz(:,2));
        xyz = xyz(r > rangeLim(1) & r < rangeLim(2), :);
        if isempty(xyz), continue; end
        R = eul2rotm([lp(k).Yaw, lp(k).Pitch, lp(k).Roll], 'ZYX');
        pts = xyz*R.' + [lp(k).X, lp(k).Y, lp(k).Z];
        [~, d] = knnsearch(tree, pts);
        f(k) = mean(d.^2);
    end
end

function n = ndtOf(r)
    % NDT の情報．2026-11-19 から LIDAR_pose.NDT_info，それより前は NDT_info．無ければ []
    n = [];
    if isfield(r,'LIDAR_pose') && isstruct(r.LIDAR_pose) && isfield(r.LIDAR_pose,'NDT_info')
        n = r.LIDAR_pose.NDT_info;
    elseif isfield(r,'NDT_info')
        n = r.NDT_info;
    end
end

function t = nowOf(r, P)
    % 点群の古さの基準の時刻 [s]．2026-11-19 から Plant.Stamp（11-26 から最新の TF の stamp），それより前の記録は受け取った直後の data.Now．無ければ NaN
    t = NaN;
    if isfield(r,'Now') && ~isempty(r.Now)
        t = r.Now;
    elseif isfield(P,'Stamp') && ~isempty(P.Stamp)
        t = P.Stamp;
    end
end


function C = palette()
    % dataviz の参照パレット（localization_tools の図と同じ）
    C = [42 120 214; 235 104 52; 27 175 122; 237 161 0]/255;
end

function ax = newFigure()
    % computation_Time（DataPlotter の setFigure）と同じ大きさと書体にする：図 560 × 420 px 相当（5.83 × 4.38 in．jpeg は 875 × 656），
    % 目盛 16 pt（軸ラベル・題はその 1.1 倍の 17.6 pt），凡例 13 pt（saveFigure でそろえる），LaTeX．DataPlotter の既定（groot）に頼らないので，
    % 単独で動かしても同じになる（-batch では既定の図が 14.7 × 8.8 in と大きく，文字が小さく見えた）
    fig = figure('Units', 'inches', 'Position', [1 1 560/96 420/96], 'Color', 'w', ...
        'DefaultTextInterpreter', 'latex', 'DefaultLegendInterpreter', 'latex', ...
        'DefaultAxesTickLabelInterpreter', 'latex');
    ax = axes(fig);
    ax.FontSize = 16;
    box on; hold on;
    ax.XColor = 'k';
    ax.YColor = 'k';
end

function timeLim(T)
    % 横軸を最初から最後の時刻にする．点が 1 つしかない（新しい組が 1 つだけなど）と範囲が作れないので，そのときは自動のまま
    if numel(T) >= 2 && T(end) > T(1)
        xlim([T(1), T(end)])
    end
end

function plotWithAverage(T, data, name, yName, P, L, key)
    % 推移と平均．P：動作の区間（背景．[] なら描かない），L・key：compareRuns がそろえた範囲（L.Time と L.(key)）
    C = palette();
    ax = newFigure();
    [hp, pn] = drawPhases(ax, P);
    h1 = plot(T, data, '-', 'Color', C(1,:), 'LineWidth', 2.0);
    [h2, av] = plot_average(T, data);
    xlabel('Time [s]')
    ylabel(yName)
    timeLim(T)
    applyLim(ax, L, key)
    placeLegend(ax, [h1, h2], {name, sprintf('Average %.3g', av)}, hp, pn, false)
end

function plotPosition(T, s, name)
    C = palette();
    ax = newFigure();
    yyaxis left
    h1 = plot(T, s(:,1), '-', 'Color', C(1,:), 'LineWidth', 2.4);
    h2 = plot(T, s(:,2), '-', 'Color', C(2,:), 'LineWidth', 1.8);
    ylabel('Position (X, Y) [m]')
    yyaxis right
    h3 = plot(T, s(:,3), '-', 'Color', C(3,:), 'LineWidth', 1.2);
    ylabel('Position (Z) [m]')
    ax.YAxis(1).Color = 'k';
    ax.YAxis(2).Color = 'k';
    xlabel('Time [s]')
    timeLim(T)
    title(name)
    legendAboveLines(ax, [h1, h2, h3], {'X', 'Y', 'Z'})
end

function plotAngle(T, s, name)
    C = palette();
    ax = newFigure();
    yyaxis left
    h1 = plot(T, s(:,4), '-', 'Color', C(1,:), 'LineWidth', 2.4);
    h2 = plot(T, s(:,5), '-', 'Color', C(2,:), 'LineWidth', 1.8);
    ylabel('Angle (Roll, Pitch) [rad]')
    yyaxis right
    h3 = plot(T, s(:,6), '-', 'Color', C(3,:), 'LineWidth', 1.2);
    ylabel('Angle (Yaw) [rad]')
    ax.YAxis(1).Color = 'k';
    ax.YAxis(2).Color = 'k';
    xlabel('Time [s]')
    timeLim(T)
    title(name)
    legendAboveLines(ax, [h1, h2, h3], {'Roll', 'Pitch', 'Yaw'})
end

function plotPlanarPose(T, s, name, P, L)
    % 左の縦軸に yaw [rad]，右の縦軸に x・y [m]．P：動作の区間（背景），L：compareRuns がそろえた範囲（L.Time・L.Yaw・L.XY）
    C = palette();
    ax = newFigure();
    yyaxis left
    [hp, pn] = drawPhases(ax, P);
    hYaw = plot(T, s(:,6), '-', 'Color', C(3,:), 'LineWidth', 2.4);
    ylabel('Yaw [rad]')
    applyLim(ax, L, 'Yaw')
    yyaxis right
    hX = plot(T, s(:,1), '-', 'Color', C(1,:), 'LineWidth', 1.8);
    hY = plot(T, s(:,2), '-', 'Color', C(2,:), 'LineWidth', 1.2);
    ylabel('Position (X, Y) [m]')
    applyLim(ax, L, 'XY')
    ax.YAxis(1).Color = 'k';
    ax.YAxis(2).Color = 'k';
    xlabel('Time [s]')
    if ~isfield(L, 'Time') || isempty(L.Time)
        timeLim(T)
    end
    title(name)
    placeLegend(ax, [hX, hY, hYaw], {'X', 'Y', 'Yaw'}, hp, pn, true)
end

function plotOdometry(T, odom)
    % 左の縦軸に角速度 omega [rad/s]，右の縦軸に速度 v [m/s]
    C = palette();
    ax = newFigure();
    yyaxis left
    hW = plot(T, odom(:,2), '-', 'Color', C(3,:), 'LineWidth', 2.4);
    ylabel('Angular velocity [rad/s]')
    yyaxis right
    hV = plot(T, odom(:,1), '-', 'Color', C(1,:), 'LineWidth', 1.6);
    ylabel('Velocity [m/s]')
    ax.YAxis(1).Color = 'k';
    ax.YAxis(2).Color = 'k';
    xlabel('Time [s]')
    timeLim(T)
    title('Wheel odometry')
    legendAboveLines(ax, [hV, hW], {'Velocity', 'Angular velocity'})
end

function legendAboveLines(ax, handles, names)
    % 左右に縦軸がある図の凡例．凡例の 'best' は片側の線しか避けないので，左右の縦軸とも上に範囲の 40 % の余白を足し，
    % 凡例を右上（線の無いところ）に置く
    for side = ["left", "right"]
        yyaxis(ax, side);
        yl = ylim(ax);
        ylim(ax, [yl(1), yl(2) + 0.4*diff(yl)]);
    end
    legend(ax, handles, names, 'Location', 'northeast');
end

function [p,average] = plot_average(T,data)
    C = palette();
    average = sum(data)/length(data);
    p = plot(T([1,end],:),[average,average], '-', 'Color', C(2,:), 'LineWidth', 1.2);
end

function saveFigure(Name, Outputdir, legendSize)
    % legendSize：凡例の文字 [pt]．既定 13（computation_Time と同じ）．地図の図は動画と同じ 14
    if nargin < 3
        legendSize = 13;
    end
	hold off;
    set(findobj(gcf, 'Type', 'Legend'), 'FontSize', legendSize);
	saveas(gcf,strcat(Outputdir,strcat('/eps/',Name)),'epsc');
    saveas(gcf,strcat(Outputdir,strcat('/jpeg/',Name)),'jpeg');
	savefig(gcf,strcat(Outputdir,strcat('/fig/',Name)));
end

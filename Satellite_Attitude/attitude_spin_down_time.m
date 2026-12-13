function time = attitude_spin_down_time(logs)
%ATTITUDE_SPIN_DOWN_TIME Absolute time of the logged spin-down transition.
    name = 'spin_down_active';
    assert(any(strcmp(logs.getElementNames,name)), ...
        'Missing %s. Use the updated satellite_attitude model.',name);
    signal = logs.getElement(name).Values;
    assert(isa(signal,'timeseries') && numel(signal.Data)==numel(signal.Time) ...
        && ~isempty(signal.Time) && signal.Time(1)<=1e-9, ...
        'Log the scalar %s signal for the entire run.',name);
    time = Inf;
    first = find(signal.Data,1);
    if ~isempty(first), time = signal.Time(first); end
end

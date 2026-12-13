function [insideSince,active] = attitude_spin_down_step(t,q,qRef,bodyRate,settings,insideSince,active)
%ATTITUDE_SPIN_DOWN_STEP Latch spin-down after a continuous sampled pointing hold.
    if active || ~settings(2) || t+1e-9<settings(1)
        return
    end

    qDot = abs(dot(q(:),qRef(:)))/(norm(q)*norm(qRef));
    if qDot>=settings(3) && norm(bodyRate)<=settings(4)
        if insideSince<0, insideSince=t; end
        active = t-insideSince+1e-9>=settings(5);
    else
        insideSince = -1;
    end
end

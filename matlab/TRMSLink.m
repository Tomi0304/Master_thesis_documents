classdef TRMSLink < matlab.System
    properties (Nontunable)
        Port    char   = 'auto' %COM8 or COM9 or other one depending on your USB-C port 
        Baud    double = 921600
        Timeout double = 0.05
    end

    properties (Access = private)
        s
        crcTable
        seq
        lastTlm
        lastStatus
        rxBuf

        missCount
        transientDisarm
        commFaultLatched
    end

    properties (Constant, Access = private)
        CMD_LEN     = 12
        TLM_LEN     = 42
        MAGIC0      = uint8(165)
        MAGIC1      = uint8(90)

        PWM_NEUTRAL = 1500
        PWM_MIN     = 1110
        PWM_MAX     = 1900

        DISARM_MISSES = 2
        LATCH_MISSES  = 3
    end

    methods
        function obj = TRMSLink(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)

        function setupImpl(obj)
            obj.crcTable = TRMSLink.buildCrcTable();
            obj.seq = uint8(0);
            obj.lastTlm = zeros(8,1);
            obj.lastStatus = uint8(0);
            obj.rxBuf = uint8([]);

            obj.missCount = uint8(0);
            obj.transientDisarm = false;
            obj.commFaultLatched = false;

            name = obj.Port;
            if strcmpi(name, 'auto')
                name = TRMSLink.findPort(obj.Baud);
                if isempty(name)
                    error('TRMSLink:NotFound', ...
                        ['No TRMS bench answered on any serial port. Check the ' ...
                         'USB-C cable and that the trms-io service is running.']);
                end
            end

            obj.s = [];
            lastErr = [];

            for attempt = 1:5
                try
                    obj.s = serialport(name, obj.Baud);
                    break
                catch err
                    lastErr = err;
                    pause(0.2);
                end
            end

            if isempty(obj.s)
                error('TRMSLink:PortBusy', ...
                    ['Could not open %s after 5 attempts. It is usually held by ' ...
                     'another MATLAB object or a still-open Simulink model. Try ' ...
                     'bdclose(''all'') then clear classes. Underlying error: %s'], ...
                    name, lastErr.message);
            end

            obj.s.Timeout = obj.Timeout;
            flush(obj.s);
        end

        function [tlm, status, ok] = stepImpl(obj, pwmMain, pwmTail, arm)
            armCmd = logical(arm);

            if obj.commFaultLatched || obj.transientDisarm
                requestedArm = false;
            else
                requestedArm = armCmd;
            end

            pm = int16(min(max(double(pwmMain), obj.PWM_MIN), obj.PWM_MAX));
            pt = int16(min(max(double(pwmTail), obj.PWM_MIN), obj.PWM_MAX));

            if requestedArm
                flags = uint8(1);
            else
                flags = uint8(0);
                pm = int16(obj.PWM_NEUTRAL);
                pt = int16(obj.PWM_NEUTRAL);
            end

            obj.writeCommand(flags, pm, pt);
            obj.seq = uint8(mod(double(obj.seq) + 1, 256));

            [frameOK, newTlm, newStatus] = obj.readTelemetry(obj.Timeout);

            if frameOK
                obj.lastTlm = newTlm;
                obj.lastStatus = newStatus;

                obj.missCount = uint8(0);

                if obj.transientDisarm && ~obj.commFaultLatched && ~armCmd
                    obj.transientDisarm = false;
                end

            else
                obj.missCount = uint8(min(255, double(obj.missCount) + 1));


                if obj.missCount >= obj.DISARM_MISSES && ~obj.transientDisarm
                    obj.transientDisarm = true;
                    obj.forceDisarm();
                end

                if obj.missCount >= obj.LATCH_MISSES
                    obj.commFaultLatched = true;
                    obj.transientDisarm = true;
                    obj.forceDisarm();
                end
            end

            tlm = obj.lastTlm;
            status = obj.lastStatus;

            ok = ~(obj.transientDisarm || obj.commFaultLatched);
        end

        function releaseImpl(obj)
            try
                obj.forceDisarm();
            catch
            end

            obj.s = [];
            obj.rxBuf = uint8([]);
        end

        function c = crc(obj, bytes)
            c = TRMSLink.crcBytes(bytes, obj.crcTable);
        end

        function num = getNumInputsImpl(~)
            num = 3;
        end

        function num = getNumOutputsImpl(~)
            num = 3;
        end

        function [a,b,c] = getOutputSizeImpl(~)
            a = [8 1];
            b = [1 1];
            c = [1 1];
        end

        function [a,b,c] = getOutputDataTypeImpl(~)
            a = 'double';
            b = 'uint8';
            c = 'logical';
        end

        function [a,b,c] = isOutputComplexImpl(~)
            a = false;
            b = false;
            c = false;
        end

        function [a,b,c] = isOutputFixedSizeImpl(~)
            a = true;
            b = true;
            c = true;
        end

        function sts = getSampleTimeImpl(obj)
            sts = obj.createSampleTime('Type','Inherited');
        end
    end

    methods (Access = private)

        function writeCommand(obj, flags, pm, pt)
            body = [ ...
                obj.MAGIC0; ...
                obj.MAGIC1; ...
                uint8(flags); ...
                uint8(0); ...
                obj.seq; ...
                uint8(0); ...
                typecast(int16(pm), 'uint8').'; ...
                typecast(int16(pt), 'uint8').' ...
            ];

            frame = [ ...
                body; ...
                typecast(uint16(obj.crc(body)), 'uint8').' ...
            ];

            write(obj.s, frame, 'uint8');
        end

        function forceDisarm(obj)
            if isempty(obj.s)
                return
            end

            try
                obj.writeCommand( ...
                    uint8(0), ...
                    int16(obj.PWM_NEUTRAL), ...
                    int16(obj.PWM_NEUTRAL));

                obj.seq = uint8(mod(double(obj.seq) + 1, 256));
            catch
            end
        end

        function [ok, tlm, status] = readTelemetry(obj, timeout)
            ok = false;
            tlm = obj.lastTlm;
            status = obj.lastStatus;

            timer = tic;

            while toc(timer) < timeout
                n = obj.s.NumBytesAvailable;

                if n > 0
                    chunk = uint8(read(obj.s, n, 'uint8'));
                    obj.rxBuf = [obj.rxBuf; chunk(:)]; %#ok<AGROW>
                else
                    pause(0.0005);
                end

                % Search for A5 5A and parse complete 42-byte telemetry frames.
                while numel(obj.rxBuf) >= 2
                    magic = find( ...
                        obj.rxBuf(1:end-1) == obj.MAGIC0 & ...
                        obj.rxBuf(2:end)   == obj.MAGIC1, ...
                        1, 'first');

                    if isempty(magic)
                        % Preserve one trailing A5 in case 5A arrives in the
                        % next USB chunk.
                        if obj.rxBuf(end) == obj.MAGIC0
                            obj.rxBuf = obj.rxBuf(end);
                        else
                            obj.rxBuf = uint8([]);
                        end
                        break
                    end

                    if magic > 1
                        obj.rxBuf(1:magic-1) = [];
                    end

                    if numel(obj.rxBuf) < obj.TLM_LEN
                        break
                    end

                    raw = obj.rxBuf(1:obj.TLM_LEN);
                    rxCrc = typecast(raw(end-1:end).', 'uint16');

                    if rxCrc == obj.crc(raw(1:end-2))
                        obj.rxBuf(1:obj.TLM_LEN) = [];

                        status = raw(3);
                        tlm = double(typecast(raw(9:40).', 'single')).';

                        ok = true;
                        return
                    end

                    obj.rxBuf(1) = [];
                end
            end
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl()
            simMode = "Interpreted execution";
        end

        function flag = showSimulateUsingImpl()
            flag = false;
        end
    end

    methods (Static)
        function name = findPort(baud)
            if nargin < 1
                baud = 921600;
            end

            name = '';
            table = TRMSLink.buildCrcTable();

            body = [ ...
                uint8(165); ...
                uint8(90); ...
                uint8(0); ...
                uint8(0); ...
                uint8(0); ...
                uint8(0); ...
                typecast(int16(1500), 'uint8').'; ...
                typecast(int16(1500), 'uint8').' ...
            ];

            crc = TRMSLink.crcBytes(body, table);
            frame = [body; typecast(uint16(crc), 'uint8').'];

            for p = flip(serialportlist("available"))
                try
                    s = serialport(p, baud);
                    s.Timeout = 0.05;
                    flush(s);

                    write(s, frame, 'uint8');

                    t = tic;
                    rx = uint8([]);

                    while toc(t) < 0.25
                        n = s.NumBytesAvailable;

                        if n > 0
                            chunk = uint8(read(s, n, 'uint8'));
                            rx = [rx; chunk(:)]; %#ok<AGROW>
                        else
                            pause(0.002);
                        end

                        if numel(rx) >= 42
                            for k = 1:(numel(rx)-41)
                                candidate = rx(k:k+41);

                                if candidate(1) ~= uint8(165) || ...
                                   candidate(2) ~= uint8(90)
                                    continue
                                end

                                receivedCrc = typecast( ...
                                    candidate(end-1:end).', 'uint16');

                                calculatedCrc = TRMSLink.crcBytes( ...
                                    candidate(1:end-2), table);

                                if receivedCrc == calculatedCrc
                                    name = char(p);
                                    delete(s);
                                    pause(0.1);
                                    return
                                end
                            end
                        end
                    end

                    delete(s);
                catch
                end
            end
        end
    end

    methods (Static, Access = private)

        function c = crcBytes(bytes, table)
            c = uint16(65535);

            for k = 1:numel(bytes)
                idx = bitxor(bitshift(c, -8), uint16(bytes(k)));
                c = bitxor( ...
                    bitshift(bitand(c, uint16(255)), 8), ...
                    table(bitand(idx, uint16(255)) + 1));
            end
        end

        function table = buildCrcTable()
            table = zeros(1,256,'uint16');

            for i = 0:255
                c = uint16(bitshift(i, 8));

                for b = 1:8 %#ok<NASGU>
                    if bitand(c, uint16(32768))
                        c = bitxor(bitshift(c, 1), uint16(4129));
                    else
                        c = bitshift(c, 1);
                    end
                end

                table(i+1) = c;
            end
        end
    end
end

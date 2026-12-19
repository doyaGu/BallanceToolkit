    // A movie contains only a frame range and one four-bit arrow mask per logic tick.
    file tape;
    file inputs;
    int nextFrame = 0;
    int lastFrame = 0;
    int rendered = 0;
    int ticks = 0;
    bool done = false;
    bool recording = false;
    bool fell = false;
    private void Fall(const BML::Context &in ctx) { if (phase == 5) fell = true; }

    private CKInputManager@ Keyboard(CKContext@ engine) {
        for (int i = 0; i < engine.GetManagerCount(); ++i) {
            CKInputManager@ input = cast<CKInputManager>(engine.GetManager(i));
            if (input !is null) return input;
        }
        return null;
    }
    private int Mask(CKInputManager@ input) {
        return (input.IsKeyDown(200) ? 1 : 0) | (input.IsKeyDown(208) ? 2 : 0) |
               (input.IsKeyDown(203) ? 4 : 0) | (input.IsKeyDown(205) ? 8 : 0);
    }
    private bool Arrows(CKInputManager@ input, int mask) {
        // CKInputManager's 256-key state, only the four direction keys.
        NativePointer keys = input.GetKeyboardState();
        if (keys.IsNull()) return false;
        (keys + 200).WriteUChar(mask & 1);
        (keys + 208).WriteUChar((mask >> 1) & 1);
        (keys + 203).WriteUChar((mask >> 2) & 1);
        (keys + 205).WriteUChar((mask >> 3) & 1);
        return Mask(input) == mask;
    }
    private void Playback(const BML::Context &in ctx) {
        if (done) return;
        CKContext@ engine;
        BML::Engine::BorrowContext(ctx, engine);
        if (engine is null) return;
        // Lock time before the map loads, including the initial physics settling ticks.
        CKTimeManager@ tm = engine.GetTimeManager();
        if (phase==0) tm.SetLastDeltaTime(16.667f);
        tm.SetMinimumDeltaTime(16.667f);
        tm.SetMaximumDeltaTime(16.667f);
        if (phase < 3) return;
        CKInputManager@ input = Keyboard(engine);
        if (input is null) { done=true; ctx.Log().Error("keyboard unavailable"); return; }
        if (lastFrame == 0) {
            done = true;
            if (tape.open("Toolkit.bin", "r") < 0 || inputs.open("ToolkitInputs.bin","w") < 0) return;
            tape.mostSignificantByteFirst = false;
            nextFrame = int(tape.readUInt(4));
            lastFrame = int(tape.readUInt(4));
            recording = tape.readUInt(1) != 0;
            if (tape.getSize() != 9 + lastFrame - nextFrame + 1) return;
            done = false;
        }
        if (phase != 5) {
            if (!recording) Arrows(input,0);
            return;
        }
        if (sample == lastFrame || fell) {
            if (!recording) Arrows(input,0);
            tape.close();
            inputs.close();
            if (streaming) motion.close();
            done = true;
            ctx.Log().Info("replay-end " + sample + " " + rendered + " " + ticks);
            file marker;
            if (marker.open("Toolkit.done","w") == 0) { marker.writeString("done"); marker.close(); }
            return;
        }
        sample = nextFrame++;
        ++ticks;
        if (abs(tm.GetLastDeltaTime() - 16.667f) > 0.0001f) {
            ctx.Log().Error("unexpected TAS timestep " + sample); done = true; return;
        }
        // Observe the tick just completed. Set up the next one only after reading it.
        int actual = Mask(input);
        int expected = int(tape.readUInt(1));
        inputs.writeUInt(actual,1);
        if (!recording && actual != expected) {
            ctx.Log().Error("input desync " + sample); done = true; return;
        }
        Track(ctx,engine,"");
        // tracked bodies
        if (sample % 1000 == 0) ctx.Log().Info("replay-progress " + sample);
        if (!recording && sample < lastFrame) {
            int next = int(tape.readUInt(1));
            tape.movePos(-1);
            if (!Arrows(input,next)) { done=true; ctx.Log().Error("arrow input unavailable"); }
        }
    }

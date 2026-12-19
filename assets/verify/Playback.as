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
    // Authoring only. Read the player and choose a key mask for the next tick.
    // No body transforms, forces or camera controls are written.
    int correctFrom = 0;
    int selected = 0;
    file guide;
    float lastX=0, lastZ=0, carryX=0, carryZ=0;
    private int Correct(CKContext@ engine, int mask) {
        float x=guide.readFloat(), z=guide.readFloat();
        CKDataArray@ level=cast<CKDataArray>(engine.GetObjectByName("CurrentLevel"));
        if (level is null) return mask;
        CK3dEntity@ ball=cast<CK3dEntity>(level.GetElementObject(0,1));
        if (ball is null) return mask;
        VxVector pos;
        ball.GetPosition(pos);
        float dx=x-pos.x, dz=z-pos.z;
        float vx=dx-lastX, vz=dz-lastZ;
        lastX=dx; lastZ=dz;
        if (nextFrame<correctFrom || abs(dx)+abs(dz)>15 || abs(vx)+abs(vz)>2) {
            carryX=0; carryZ=0; return mask;
        }
        carryX+=0.9f*dx+22*vx+((mask&1)-((mask>>1)&1));
        carryZ+=0.9f*dz+22*vz+(((mask>>2)&1)-((mask>>3)&1));
        int u=carryX>0.5f?1:(carryX< -0.5f?-1:0);
        int l=carryZ>0.5f?1:(carryZ< -0.5f?-1:0);
        carryX-=u; carryZ-=l;
        if(abs(carryX)>0.5f)carryX=0;
        if(abs(carryZ)>0.5f)carryZ=0;
        return (u==1?1:(u==-1?2:0))+(l==1?4:(l==-1?8:0));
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
            if (correctFrom > 0) {
                if (guide.open("ToolkitGuide.bin","r") < 0) return;
                guide.mostSignificantByteFirst = false;
            }
            tape.mostSignificantByteFirst = false;
            nextFrame = int(tape.readUInt(4));
            lastFrame = int(tape.readUInt(4));
            recording = tape.readUInt(1) != 0;
            if (tape.getSize() != 9 + lastFrame - nextFrame + 1) return;
            done = false;
        }
        if (phase != 5) {
            Arrows(input,0);
            return;
        }
        if (sample == lastFrame || fell) {
            if (!recording) Arrows(input,0);
            tape.close();
            inputs.close();
            if (streaming) motion.close();
            if (buffering) visuals.close();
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
        if (correctFrom > 0) expected = selected;
        inputs.writeUInt(actual,1);
        if (!recording && actual != expected) {
            ctx.Log().Error("input desync " + sample); done = true; return;
        }
        Track(ctx,engine,"");
        // tracked bodies
        if (sample % 1000 == 0) ctx.Log().Info("replay-progress " + sample);
        if (sample == parkAt) { Park(tm); return; }
        if (!recording && sample < lastFrame) {
            int next = int(tape.readUInt(1));
            tape.movePos(-1);
            if (correctFrom > 0) { next=Correct(engine,next); selected=next; }
            if (!Arrows(input,next)) { done=true; ctx.Log().Error("arrow input unavailable"); }
        }
    }

    // Keep the live game parked without serializing or replacing CK/IVP objects.
    // Render callbacks continue to service the window while logic ticks are gated.
    int parkAt = 0;
    bool parked = false;
    bool firstDraw = false;
    uint limits = 0;
    float renderRate = 0;
    float behaviorRate = 0;
    private void Park(CKTimeManager@ tm) {
        parked = true;
        firstDraw = true;
        limits = tm.GetLimitOptions();
        renderRate = tm.GetFrameRateLimit();
        behaviorRate = tm.GetBehavioralRateLimit();
        tm.ChangeLimitOptions(CK_FRAMERATE_LIMIT, CK_BEHRATE_LIMIT);
        tm.SetBehavioralRateLimit(0.00001f);
        tm.SetFrameRateLimit(24);
        file marker;
        if (marker.open("Toolkit.parked","w") == 0) {
            marker.writeString("ready");
            marker.close();
        }
    }
    private bool Resume(const BML::Context &in ctx) {
        if (!parked) return false;
        if (firstDraw) { firstDraw = false; return false; }
        file marker;
        if (marker.open("Toolkit.resume","r") != 0) return true;
        marker.close();
        CKContext@ engine;
        BML::Engine::BorrowContext(ctx,engine);
        if (engine is null) return true;
        tape.close();
        if (tape.open("ToolkitBranch.bin","r") != 0 || tape.setPos(9 + ticks) != 0) {
            done = true; ctx.Log().Error("TAS branch unavailable"); return true;
        }
        int mask = int(tape.readUInt(1));
        tape.movePos(-1);
        if (!Arrows(Keyboard(engine),mask)) {
            done = true; ctx.Log().Error("TAS resume input unavailable"); return true;
        }
        CKTimeManager@ tm = engine.GetTimeManager();
        tm.SetFrameRateLimit(renderRate);
        tm.SetBehavioralRateLimit(behaviorRate);
        tm.ChangeLimitOptions(CK_FRAMERATE_LIMITS(limits & 240), CK_FRAMERATE_LIMITS(limits & 15));
        parked = false;
        ctx.Log().Info("resumed " + sample);
        return true;
    }

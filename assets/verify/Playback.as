    // The host stages a fixed-width little-endian stream beside the isolated Player.
    file tape;
    int nextFrame = 0;
    int lastFrame = 0;
    int rendered = 0;
    int observed = 0;
    int firstDrift = 0;
    int wrongBall = 0;
    bool poses = false;
    bool done = false;
    private bool Arrows(CKContext@ engine, int mask) {
        for (int i = 0; i < engine.GetManagerCount(); ++i) {
            CKInputManager@ input = cast<CKInputManager>(engine.GetManager(i));
            if (input is null) continue;
            // CKInputManager returns its 256-key state. Change only the four arrows.
            NativePointer keys = input.GetKeyboardState();
            if (keys.IsNull()) return false;
            (keys + 200).WriteUChar(mask & 1);
            (keys + 208).WriteUChar((mask >> 1) & 1);
            (keys + 203).WriteUChar((mask >> 2) & 1);
            (keys + 205).WriteUChar((mask >> 3) & 1);
            return input.IsKeyDown(200) == ((mask & 1) != 0) &&
                   input.IsKeyDown(208) == ((mask & 2) != 0) &&
                   input.IsKeyDown(203) == ((mask & 4) != 0) &&
                   input.IsKeyDown(205) == ((mask & 8) != 0);
        }
        return false;
    }
    private void Playback(const BML::Context &in ctx) {
        if (phase != 5 || done) return;
        CKContext@ engine;
        BML::Engine::BorrowContext(ctx, engine);
        if (engine is null) return;
        if (lastFrame == 0) {
            done = true;
            if (tape.open("Toolkit.bin", "r") < 0) return;
            tape.mostSignificantByteFirst = false;
            nextFrame = int(tape.readUInt(4));
            lastFrame = int(tape.readUInt(4));
            poses = tape.readUInt(4) != 0;
            if (tape.getSize() != 12 + 66 * (lastFrame - nextFrame + 1)) return;
            CKTimeManager@ tm = engine.GetTimeManager();
            tm.SetMinimumDeltaTime(16.667f);
            tm.SetMaximumDeltaTime(16.667f);
            done = false;
        }
        // Once a key run leaves the recorded route, further arrow presses no longer verify it.
        if (sample == lastFrame || (!poses && firstDrift > 0)) {
            if (!poses) Arrows(engine, 0);
            tape.close();
            done = true;
            ctx.Log().Info("replay-end " + sample + " " + rendered + " " + observed + " " + firstDrift + " " + wrongBall);
            file marker;
            if (marker.open("Toolkit.done","w") == 0) { marker.writeString("done"); marker.close(); }
            return;
        }
        if (nextFrame <= sample || nextFrame > lastFrame) { done = true; return; }
        sample = nextFrame++;
        int material = int(tape.readUInt(1));
        int mask = int(tape.readUInt(1));
        VxMatrix m;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) m[i][j] = tape.readFloat();
        if (material != 0) {
            CKDataArray@ levels = cast<CKDataArray>(engine.GetObjectByName("CurrentLevel"));
            if (levels is null || levels.GetRowCount() == 0 || levels.GetColumnCount() < 2) { done = true; return; }
            CK3dEntity@ ball = cast<CK3dEntity>(levels.GetElementObject(0, 1));
            if (ball !is null) {
                ++observed;
                string expected = material == 1 ? "Ball_Wood" : (material == 2 ? "Ball_Stone" : "Ball_Paper");
                if (BML::CK::GetName(ball) != expected) ++wrongBall;
                if (poses) ball.SetWorldMatrix(m);
                const VxMatrix actual = ball.GetWorldMatrix();
                float x = m[3][0]-actual[3][0], y = m[3][1]-actual[3][1], z = m[3][2]-actual[3][2];
                if (firstDrift == 0 && !(x*x+y*y+z*z <= 1.0f)) {
                    firstDrift = sample;
                    ctx.Log().Info("replay-drift " + sample + " " + x + " " + y + " " + z);
                }
            }
        }
        if (sample % 1000 == 0) ctx.Log().Info("replay-progress " + sample + " " + firstDrift + " " + wrongBall);
        // OnProcess follows physics. Submit the arrows for the next tick.
        if (!poses && !Arrows(engine, mask)) { done = true; ctx.Log().Error("arrow input unavailable"); }
    }

[bml.mod id="ToolkitProbe" name="Toolkit probe" version="1.0.0"]
class ToolkitProbe {
    // Wait for stock menu actions, then observe player control without changing the camera.
    int phase = 0;
    private void Attach(const BML::Context &in ctx, const BML::PhysicalizeEvent &in ev) {
        if (phase >= 3) ctx.Log().Info("physicalize " + sample + " " + ev.TargetId + " " + ev.EnableCollision + " " + ev.Fixed + " " + ev.TargetName);
    }
    private void Detach(const BML::Context &in ctx, const BML::ObjectEvent &in ev) {
        if (phase >= 3) ctx.Log().Info("unphysicalize " + sample + " " + ev.TargetId + " " + ev.TargetName);
    }
    void OnLoad(const BML::Context &in ctx) {
        ctx.Events().OnPhysicalize(BML::PhysicalizeEventCallback(this.Attach));
        ctx.Events().OnUnphysicalize(BML::ObjectEventCallback(this.Detach));
        ctx.Log().Info("probe-ready");
        ctx.Events().OnPostStartMenu(BML::EventCallback(this.Menu));
        ctx.Events().OnPreCheckpointReached(BML::EventCallback(this.Checkpoint));
        ctx.Events().OnBallNavActive(BML::EventCallback(this.Play));
    }
    private void Checkpoint(const BML::Context &in ctx) {
        if (phase == 5) ctx.Log().Info("checkpoint-tick " + (sample + 1));
    }
    private void Menu(const BML::Context &in ctx) {
        if (phase == 0) phase = 1;
    }
    private void Play(const BML::Context &in ctx) {
        if (phase == 3) phase = 4;
    }
    // CKCID_2DENTITY = 27, CKCID_BEHAVIOR = 8, CKCID_DATAARRAY = 52.
    // Missing controls must not count as proof that the menu has closed.
    private bool HasVisibility(const BML::Context &in ctx, const string &in name, bool expected = true) {
        BML::ObjectRef objectRef;
        BML::Scene::ObjectInfo info;
        return ctx.Scene().FindObject(name, 27, objectRef) == BML::ERROR_OK &&
               ctx.Scene().ReadObject(objectRef, info) == BML::ERROR_OK && info.Visible == expected;
    }
    private void Activate(const BML::Context &in ctx, const string &in script, const string &in action) {
        BML::ObjectRef objectRef;
        CKObject@ obj;
        ctx.Scene().FindObject(script, 8, objectRef);
        BML::Engine::BorrowObject(ctx, objectRef, 8, obj);
        CKBehavior@ graph = cast<CKBehavior>(obj);
        if (graph !is null) {
            for (int i = 0; i < graph.GetSubBehaviorCount(); ++i) {
                CKBehavior@ node = graph.GetSubBehavior(i);
                if (node !is null && BML::CK::GetName(node) == action) {
                    node.ActivateInput(0);
                    node.Activate();
                    ctx.Log().Info("activated " + script + " " + action);
                    return;
                }
            }
        }
        ctx.Log().Error("missing " + script + " " + action);
    }
    void OnProcess(const BML::Context &in ctx) {
        SaveFrame(ctx);
        if (phase == 1 && HasVisibility(ctx, "M_Main_But_1")) {
            phase = 2;
            Activate(ctx, "Menu_Main", "Start");
        } else if (phase == 2 && HasVisibility(ctx, "M_Start_But_01") && HasVisibility(ctx, "M_Main_But_1", false)) {
            phase = 3;
            int status = -1;
            int code = ctx.Commands().Execute("map load Toolkit.nmo", status);
            ctx.Log().Info("map-command " + code + " " + status);
        } else if (phase == 4) {
            if (!HasVisibility(ctx, "M_Main_But_1", false) ||
                !HasVisibility(ctx, "M_Start_But_01", false) ||
                !HasVisibility(ctx, "M_Start_But_Back", false)) return;
            phase = 5;
            ctx.Log().Info("menus-closed");
            // Read the live Gameplay.nmo array directly, including on BML+ 0.4 SDL.
            BML::ObjectRef current;
            CKObject@ obj;
            ctx.Scene().FindObject("CurrentLevel", 52, current);
            BML::Engine::BorrowObject(ctx, current, 52, obj);
            CKDataArray@ levels = cast<CKDataArray>(obj);
            if (levels is null || levels.GetRowCount() == 0 || levels.GetColumnCount() < 2) return;
            CKObject@ ball = levels.GetElementObject(0, 1);
            if (ball !is null) ctx.Log().Info("active-ball " + BML::CK::GetName(ball));
        }
    }
    int sample = 0;
    int pending = 0;
    file motion;
    bool streaming = false;
    private void Track(const BML::Context &in ctx, CKContext@ engine, const string &in name) {
        CK3dEntity@ entity;
        if (name == "") {
            CKDataArray@ current = cast<CKDataArray>(engine.GetObjectByName("CurrentLevel"));
            if (current !is null && current.GetRowCount() > 0 && current.GetColumnCount() >= 2)
                @entity = cast<CK3dEntity>(current.GetElementObject(0, 1));
        } else {
            CKObject@ obj = engine.GetObjectByName(name);
            while (obj !is null) {
                CK3dEntity@ candidate = cast<CK3dEntity>(obj);
                if (candidate !is null) {
                    if (entity !is null) return;
                    @entity = candidate;
                }
                @obj = engine.GetObjectByName(name, obj);
            }
        }
        if (entity is null) return;
        if (!streaming) {
            if (motion.open("ToolkitMotion.csv","w") != 0) return;
            streaming = true;
            motion.writeString("frame,id,name,m0,m1,m2,m3,m4,m5,m6,m7,m8,m9,m10,m11,m12,m13,m14,m15\n");
        }
        const VxMatrix m = entity.GetWorldMatrix();
        string row = "" + sample + "," + entity.GetID() + ",\"" + BML::CK::GetName(entity) + "\"";
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) row += "," + formatFloat(m[i][j],"",0,9);
        motion.writeString(row + "\n");
    }
    private string MatrixRows(const VxMatrix &in m) {
        string result = "";
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) result += " " + m[i][j];
        return result;
    }
    // Log callbacks can flush to disk and draw the console. Buffer replay samples
    // separately so dense observation does not stall the game for each matrix.
    file visuals;
    bool buffering = false;
    private void Visual(const BML::Context &in ctx, const string &in line) {
        if (!streaming) { ctx.Log().Info(line); return; }
        if (!buffering) {
            if (visuals.open("ToolkitVisual.log", "w") != 0) return;
            buffering = true;
        }
        visuals.writeString("[ToolkitProbe] " + line + "\n");
    }
    void OnRender(const BML::Context &in ctx, const BML::RenderEvent &in event) {
        if (phase != 5) return;
        ++sample;
        if (!(false /* samples */)) return;
        CKRenderContext@ rc;
        CKContext@ engine;
        BML::Engine::BorrowRenderContext(ctx, rc);
        BML::Engine::BorrowContext(ctx, engine);
        if (rc is null || engine is null) return;
        CKDataArray@ levels = cast<CKDataArray>(engine.GetObjectByName("CurrentLevel"));
        if (levels is null || levels.GetRowCount() < 1 || levels.GetColumnCount() < 2) return;
        CK3dEntity@ ball = cast<CK3dEntity>(levels.GetElementObject(0, 1));
        if (ball is null) return;
        // Capture the renderer's actual material channels separately from Shadow membership.
        CKObject@ groupObject = engine.GetObjectByName("Shadow");
        int receivers = 0;
        while (groupObject !is null) {
            CKGroup@ group = cast<CKGroup>(groupObject);
            if (group !is null) {
                for (int i = 0; i < group.GetObjectCount(); ++i) {
                    CK3dEntity@ obj = cast<CK3dEntity>(group.GetObject(i));
                    if (obj is null || !obj.IsVisible()) continue;
                    CKMesh@ mesh = obj.GetCurrentMesh();
                    if (mesh is null) continue;
                    ++receivers;
                    for (int k = 0; k < mesh.GetChannelCount(); ++k) {
                        CKMaterial@ mat = mesh.GetChannelMaterial(k);
                        /* shadow control */
                        if (mat !is null) Visual(ctx, "receiver " + sample + " " + BML::CK::GetName(obj) + " " + BML::CK::GetName(mat));
                    }
                }
            }
            @groupObject = engine.GetObjectByName("Shadow", groupObject);
        }
        Visual(ctx, "receivers " + sample + " " + receivers);
        string tag = "visual " + sample + " ";
        Visual(ctx, tag + "view" + MatrixRows(rc.GetViewTransformationMatrix()));
        Visual(ctx, tag + "projection" + MatrixRows(rc.GetProjectionTransformationMatrix()));
        Visual(ctx, tag + "ball " + BML::CK::GetName(ball) + MatrixRows(ball.GetWorldMatrix()));
        // watched objects
        pending = sample;
    }
    private void Observe(const BML::Context &in ctx, CKContext@ engine, const string &in tag,
                         const string &in name, int index) {
        CK3dEntity@ entity;
        CKObject@ obj = engine.GetObjectByName(name);
        while (obj !is null) {
            CK3dEntity@ candidate = cast<CK3dEntity>(obj);
            if (candidate !is null) {
                if (entity !is null) return;
                @entity = candidate;
            }
            @obj = engine.GetObjectByName(name, obj);
        }
        if (entity !is null) Visual(ctx, tag + "body " + index + MatrixRows(entity.GetWorldMatrix()));
    }
    // SDL GPU permits backbuffer readback only after the scene has closed.
    private void SaveFrame(const BML::Context &in ctx) {
        if (pending == 0) return;
        pending = 0;
        CKRenderContext@ rc;
        BML::Engine::BorrowRenderContext(ctx, rc);
        if (rc is null) return;
        string tag = "visual " + sample + " ";
        VxRect rect;
        rect.SetCorners(0, 0, rc.GetWidth(), rc.GetHeight());
        int result = rc.DumpToFile("frame-" + sample + ".bmp", rect, VXBUFFER_BACKBUFFER);
        Visual(ctx, tag + "capture " + result + " " + rc.GetWidth() + " " + rc.GetHeight());
    }
}

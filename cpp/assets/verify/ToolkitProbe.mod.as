[bml.mod id="ToolkitProbe" name="Toolkit probe" version="1.0.0"]
class ToolkitProbe {
    // Wait for stock menu actions, then observe player control without changing the camera.
    int phase = 0;
    void OnLoad(const BML::Context &in ctx) {
        ctx.Log().Info("probe-ready");
        ctx.Events().OnPostStartMenu(BML::EventCallback(this.Menu));
        ctx.Events().OnBallNavActive(BML::EventCallback(this.Play));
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
}

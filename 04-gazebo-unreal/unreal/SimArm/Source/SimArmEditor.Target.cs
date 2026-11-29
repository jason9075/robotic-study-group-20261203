using UnrealBuildTool;

public class SimArmEditorTarget : TargetRules
{
    public SimArmEditorTarget(TargetInfo Target) : base(Target)
    {
        Type = TargetType.Editor;
        DefaultBuildSettings = BuildSettingsVersion.Latest;
        IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
        ExtraModuleNames.Add("SimArm");
    }
}

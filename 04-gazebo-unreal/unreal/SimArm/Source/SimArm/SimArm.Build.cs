using UnrealBuildTool;

public class SimArm : ModuleRules
{
    public SimArm(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new[]
        {
            "Core",
            "CoreUObject",
            "Engine",
            "Json",        // link-pose-v1 is JSON
            "Networking",  // FUdpSocketBuilder
            "Sockets",
            "XmlParser",   // the renderer reads the URDF itself (visual origins, colours)
        });
    }
}

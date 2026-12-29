using UnrealBuildTool;

public class FusionInspector : ModuleRules
{
	public FusionInspector(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "InputCore" });
		PrivateDependencyModuleNames.AddRange(new string[] { "Slate", "SlateCore", "ApplicationCore", "MediaAssets", "Media", "MediaUtils", "Json", "ImageWrapper" });
	}
}

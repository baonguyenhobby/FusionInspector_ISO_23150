using UnrealBuildTool;
using System.Collections.Generic;

public class FusionInspectorTarget : TargetRules
{
	public FusionInspectorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.V2;
		ExtraModuleNames.Add("FusionInspector");
	}
}

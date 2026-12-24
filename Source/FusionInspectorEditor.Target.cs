using UnrealBuildTool;
using System.Collections.Generic;

public class FusionInspectorEditorTarget : TargetRules
{
	public FusionInspectorEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.V2;
		ExtraModuleNames.Add("FusionInspector");
	}
}

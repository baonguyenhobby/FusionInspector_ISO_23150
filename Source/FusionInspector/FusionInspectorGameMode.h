#pragma once
#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "FusionInspectorGameMode.generated.h"

class UMediaPlayer;
class UFileMediaSource;
class UMediaTexture;
class SWidget;
class FFusionDataset;

/**
 * Loads Data/inspector_data.json, opens the rendered BEV video with the Media Framework
 * and puts the Slate inspector UI on the game viewport. No level content is needed.
 * Data folder: <Project>/Data, or -FusionData="C:/path/to/folder" on the command line.
 */
UCLASS()
class AFusionInspectorGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	AFusionInspectorGameMode();
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:
	void SetupInput();

	UFUNCTION()
	void HandleSeekCompleted();

	UPROPERTY(Transient) UMediaPlayer* MediaPlayer = nullptr;
	UPROPERTY(Transient) UFileMediaSource* MediaSource = nullptr;
	UPROPERTY(Transient) UMediaTexture* MediaTexture = nullptr;
	UPROPERTY(Transient) class AFusion3DScene* Scene3DActor = nullptr;

	TSharedPtr<FFusionDataset> Dataset;
	TSharedPtr<SWidget> RootWidget;
	TSharedPtr<class SFusionInspector> Inspector;
};

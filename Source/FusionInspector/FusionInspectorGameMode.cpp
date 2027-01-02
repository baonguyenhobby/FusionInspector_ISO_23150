#include "FusionInspectorGameMode.h"
#include "FusionInspector.h"
#include "FusionDataset.h"
#include "SFusionInspector.h"
#include "CalibDataset.h"
#include "Scene3DData.h"
#include "Fusion3DScene.h"
#include "HAL/FileManager.h"
#include "MediaPlayer.h"
#include "FileMediaSource.h"
#include "MediaTexture.h"
#include "MediaPlayerFacade.h"
#include "MediaSampleQueue.h"
#include "Engine/World.h"
#include "Engine/GameViewportClient.h"
#include "GameFramework/PlayerController.h"
#include "Misc/Paths.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "TimerManager.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Text/STextBlock.h"
#include "Styling/CoreStyle.h"

AFusionInspectorGameMode::AFusionInspectorGameMode()
{
	DefaultPawnClass = nullptr;      // UI application: no pawn; the 3D view is painted with Slate
}

void AFusionInspectorGameMode::BeginPlay()
{
	Super::BeginPlay();

	// Data set folder: -FusionData=BEVFusion (default) | Classic | any absolute folder path.
	// A relative name is looked up under <Project>/Data.
	FString DataDir = TEXT("BEVFusion");
	FParse::Value(FCommandLine::Get(), TEXT("FusionData="), DataDir);
	if (FPaths::IsRelative(DataDir))
	{
		DataDir = FPaths::Combine(FPaths::ProjectDir(), TEXT("Data"), DataDir);
	}
	DataDir = FPaths::ConvertRelativePathToFull(DataDir);

	Dataset = MakeShared<FFusionDataset>();
	FString Error;
	const FString JsonPath = FPaths::Combine(DataDir, TEXT("inspector_data.json"));
	const bool bLoaded = Dataset->Load(JsonPath, Error);

	FString VideoPath;
	if (bLoaded)
	{
		VideoPath = FPaths::Combine(DataDir, Dataset->VideoFile);
		// <name>_hq.<ext> next to it = the same video in higher quality (local file, too large for the repository)
		const FString HqPath = FPaths::Combine(FPaths::GetPath(VideoPath),
			FPaths::GetBaseFilename(VideoPath) + TEXT("_hq") + FPaths::GetExtension(VideoPath, true));
		if (FPaths::FileExists(HqPath))
		{
			VideoPath = HqPath;
		}
		UE_LOG(LogFusionInspector, Log, TEXT("Video: %s"), *VideoPath);
		if (!FPaths::FileExists(VideoPath))
		{
			Error = FString::Printf(TEXT("Video not found: %s"), *VideoPath);
		}
	}

	if (bLoaded && Error.IsEmpty())
	{
		MediaPlayer = NewObject<UMediaPlayer>(this, TEXT("FusionMediaPlayer"));
		MediaPlayer->PlayOnOpen = false;
		MediaPlayer->SetLooping(false);

		MediaTexture = NewObject<UMediaTexture>(this, TEXT("FusionMediaTexture"));
		MediaTexture->AutoClear = true;
		MediaTexture->ClearColor = FLinearColor::Black;
		MediaTexture->SetMediaPlayer(MediaPlayer);
		MediaTexture->UpdateResource();

		MediaSource = NewObject<UFileMediaSource>(this, TEXT("FusionMediaSource"));
		MediaSource->SetFilePath(VideoPath);
		if (!MediaPlayer->OpenSource(MediaSource))
		{
			Error = FString::Printf(TEXT("Media Framework could not open %s (is the WmfMedia plugin enabled?)"), *VideoPath);
		}
	}

	if (Error.IsEmpty())
	{
		// Second sink next to the media texture: gives the time stamp of every decoded frame.
		FFusionSampleQueuePtr SampleQueue = MakeShared<FMediaTextureSampleQueue, ESPMode::ThreadSafe>();
		MediaPlayer->GetPlayerFacade()->AddVideoSampleSink(SampleQueue.ToSharedRef());
		// Optional online-calibration data: <data set folder>/Calibration if it exists, else <Project>/Data/Calibration
		// (nuScenes), or -CalibData=<folder name under Data | folder | calib_data.json>. Missing, or recorded on another
		// scene than the data set = no calibration tab.
		FString CalibPath = FPaths::Combine(DataDir, TEXT("Calibration"));
		if (!IFileManager::Get().DirectoryExists(*CalibPath))
		{
			CalibPath = TEXT("Calibration");
		}
		FParse::Value(FCommandLine::Get(), TEXT("CalibData="), CalibPath);
		if (FPaths::IsRelative(CalibPath))
		{
			CalibPath = FPaths::Combine(FPaths::ProjectDir(), TEXT("Data"), CalibPath);
		}
		CalibPath = FPaths::ConvertRelativePathToFull(CalibPath);
		if (IFileManager::Get().DirectoryExists(*CalibPath))
		{
			CalibPath = FPaths::Combine(CalibPath, TEXT("calib_data.json"));
		}
		TSharedPtr<FCalibDataset> Calib;
		if (FPaths::FileExists(CalibPath))
		{
			Calib = MakeShared<FCalibDataset>();
			FString CalibError;
			if (!Calib->Load(CalibPath, CalibError))
			{
				UE_LOG(LogFusionInspector, Warning, TEXT("Calibration tab disabled: %s"), *CalibError);
				Calib.Reset();
			}
			else if (Calib->Scene != Dataset->Scene)
			{
				UE_LOG(LogFusionInspector, Log, TEXT("Calibration data belongs to \"%s\", not to \"%s\": calibration tab hidden"), *Calib->Scene, *Dataset->Scene);
				Calib.Reset();
			}
		}
		else
		{
			UE_LOG(LogFusionInspector, Log, TEXT("No calibration data at %s (run Tools/export_calib.py): calibration tab hidden"), *CalibPath);
		}

		// 3D view: ego vehicle, annotations and road data from <data set folder>/Scene3D if it exists, else from
		// <Project>/Data/Scene3D (shared by the nuScenes data sets), or -Scene3D=<folder|json>. Without a file for this
		// scene the 3D view still shows the fused objects.
		FString ScenePath = FPaths::Combine(DataDir, TEXT("Scene3D"));
		if (!IFileManager::Get().DirectoryExists(*ScenePath))
		{
			ScenePath = TEXT("Scene3D");
		}
		FParse::Value(FCommandLine::Get(), TEXT("Scene3D="), ScenePath);
		if (FPaths::IsRelative(ScenePath))
		{
			ScenePath = FPaths::Combine(FPaths::ProjectDir(), TEXT("Data"), ScenePath);
		}
		ScenePath = FPaths::ConvertRelativePathToFull(ScenePath);
		if (IFileManager::Get().DirectoryExists(*ScenePath))
		{
			ScenePath = FPaths::Combine(ScenePath, TEXT("scene3d.json"));
		}
		TSharedPtr<FScene3DData> Scene3D;
		if (FPaths::FileExists(ScenePath))
		{
			Scene3D = MakeShared<FScene3DData>();
			FString SceneError;
			if (!Scene3D->Load(ScenePath, SceneError))
			{
				UE_LOG(LogFusionInspector, Warning, TEXT("3D scene data not loaded: %s"), *SceneError);
				Scene3D.Reset();
			}
			else if (Scene3D->Scene != Dataset->Scene)
			{
				UE_LOG(LogFusionInspector, Log, TEXT("3D scene data belongs to \"%s\", not to \"%s\": not used"), *Scene3D->Scene, *Dataset->Scene);
				Scene3D.Reset();
			}
			else
			{
				Scene3D->LoadDrive(FPaths::Combine(FPaths::GetPath(ScenePath), TEXT("drive.json")));   // optional
			}
		}
		else
		{
			UE_LOG(LogFusionInspector, Log, TEXT("No 3D scene data at %s (run Tools/export_scene3d.py): 3D view with the fused objects only"), *ScenePath);
		}
		FActorSpawnParameters SpawnParams;
		SpawnParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		Scene3DActor = GetWorld()->SpawnActor<AFusion3DScene>(FVector::ZeroVector, FRotator::ZeroRotator, SpawnParams);
		if (Scene3DActor)
		{
			Scene3DActor->SetData(Dataset, Scene3D);
		}

		Inspector = SNew(SFusionInspector).Dataset(Dataset).MediaPlayer(MediaPlayer).MediaTexture(MediaTexture).MediaSource(MediaSource).SampleQueue(SampleQueue)
			.Calibration(Calib)
			.Scene3D(Scene3DActor);
		RootWidget = Inspector;
		MediaPlayer->OnSeekCompleted.AddDynamic(this, &AFusionInspectorGameMode::HandleSeekCompleted);
	}
	else
	{
		UE_LOG(LogFusionInspector, Error, TEXT("%s"), *Error);
		RootWidget = SNew(SBox).HAlign(HAlign_Center).VAlign(VAlign_Center)
			[
				SNew(STextBlock).Font(FCoreStyle::GetDefaultFontStyle("Bold", 14)).ColorAndOpacity(FLinearColor(1.f, 0.4f, 0.3f))
				.Text(FText::FromString(Error + TEXT("\n\nExpected inspector_data.json and the video in Data/BEVFusion,\nor pass -FusionData=Classic or -FusionData=\"C:/path/to/folder\".")))
			];
	}

	if (UGameViewportClient* Viewport = GetWorld()->GetGameViewport())
	{
		Viewport->AddViewportWidgetContent(RootWidget.ToSharedRef(), 10);
	}
	// The player controller may not exist yet on the first frame (PIE); set input on the next tick.
	GetWorldTimerManager().SetTimerForNextTick(this, &AFusionInspectorGameMode::SetupInput);
}

void AFusionInspectorGameMode::SetupInput()
{
	APlayerController* PC = GetWorld()->GetFirstPlayerController();
	if (!PC)
	{
		GetWorldTimerManager().SetTimerForNextTick(this, &AFusionInspectorGameMode::SetupInput);
		return;
	}
	PC->bShowMouseCursor = true;
	FInputModeUIOnly Mode;
	Mode.SetWidgetToFocus(RootWidget);
	Mode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
	PC->SetInputMode(Mode);
}

void AFusionInspectorGameMode::HandleSeekCompleted()
{
	if (Inspector.IsValid()) { Inspector->NotifySeekCompleted(); }
}

void AFusionInspectorGameMode::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	if (UGameViewportClient* Viewport = GetWorld() ? GetWorld()->GetGameViewport() : nullptr)
	{
		if (RootWidget.IsValid()) { Viewport->RemoveViewportWidgetContent(RootWidget.ToSharedRef()); }
	}
	if (MediaPlayer) { MediaPlayer->Close(); }
	RootWidget.Reset();
	Inspector.Reset();
	Super::EndPlay(EndPlayReason);
}

#include "FusionInspectorGameMode.h"
#include "FusionInspector.h"
#include "FusionDataset.h"
#include "SFusionInspector.h"
#include "CalibDataset.h"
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
	DefaultPawnClass = nullptr;      // pure UI application: no pawn, no 3D scene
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
		// Optional online-calibration data (same scene for every data set): <Project>/Data/Calibration,
		// or -CalibData=<folder name under Data | folder | calib_data.json>. Missing = no calibration tab.
		FString CalibPath = TEXT("Calibration");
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
		}
		else
		{
			UE_LOG(LogFusionInspector, Log, TEXT("No calibration data at %s (run Tools/export_calib.py): calibration tab hidden"), *CalibPath);
		}

		Inspector = SNew(SFusionInspector).Dataset(Dataset).MediaPlayer(MediaPlayer).MediaTexture(MediaTexture).SampleQueue(SampleQueue)
			.Calibration(Calib);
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

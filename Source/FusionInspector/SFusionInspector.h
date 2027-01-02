#pragma once
#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "UObject/WeakObjectPtrTemplates.h"
#include "Widgets/Input/SComboBox.h"
#include "MediaSampleQueue.h"

/** Shared pointer to a decoded-video sample queue (typedef: the comma would break SLATE_ARGUMENT). */
typedef TSharedPtr<FMediaTextureSampleQueue, ESPMode::ThreadSafe> FFusionSampleQueuePtr;

class FFusionDataset;
class FCalibDataset;
class SCalibrationView;
class AFusion3DScene;
class UMediaPlayer;
class UMediaSource;
class UMediaTexture;
class SIsoTable;
class SObjectList;
class SHorizontalBox;
class SWidgetSwitcher;

/**
 * Root widget: video (left) with timeline, object inspector (right) with tabs
 * PMOI (fused object signals) | Track history | one tab per detection table of the dataset
 * (classic: RDI radar + CDI camera; BEVFusion: RDI radar + BEVFusion objects)
 * | Extrinsic calibration (online LiDAR-camera calibration per cycle, book Fig. 3.2) if its data is present.
 * Keys: Space play/pause, Left/Right one cycle, Home/End, Esc clears the selection, V left pane.
 */
class SFusionInspector : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SFusionInspector) {}
	SLATE_ARGUMENT(TSharedPtr<FFusionDataset>, Dataset)
	SLATE_ARGUMENT(UMediaPlayer*, MediaPlayer)
	SLATE_ARGUMENT(UMediaTexture*, MediaTexture)
	/** The video file, to open it again after the player has run to its end. */
	SLATE_ARGUMENT(TWeakObjectPtr<UMediaSource>, MediaSource)
	/** Receives every decoded video sample: its time stamp tells which frame is really on screen. */
	SLATE_ARGUMENT(FFusionSampleQueuePtr, SampleQueue)
	/** Optional: online extrinsic calibration data (adds the "Extrinsic calibration" tab). */
	SLATE_ARGUMENT(TSharedPtr<FCalibDataset>, Calibration)
	/** Optional: the 3D scene actor (adds the "3D" and "Video + 3D" views of the left pane). */
	SLATE_ARGUMENT(TWeakObjectPtr<AFusion3DScene>, Scene3D)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

	virtual void Tick(const FGeometry& AllottedGeometry, const double InCurrentTime, const float InDeltaTime) override;

	/** Called by the GameMode when UMediaPlayer::OnSeekCompleted fires. */
	void NotifySeekCompleted();
	virtual bool SupportsKeyboardFocus() const override { return true; }
	virtual FReply OnKeyDown(const FGeometry& MyGeometry, const FKeyEvent& InKeyEvent) override;

private:
	// Playback
	bool IsPlaying() const;
	void TogglePlay();
	void StartPlay();
	void Pause();
	void SeekToFrame(int32 NewFrame);
	void IssueSeek(int32 Frame, bool bRetry = false);
	void DrainSamples();
	void FinishSeek();
	bool IsSettling() const { return bSeekInFlight || SettleTicks > 0 || RequestedFrame != CurrentFrame; }
	int32 FrameFromPlayerTime() const;

	// Selection / inspector
	void OnVideoClicked(FVector2D VideoPx);
	void SelectObject(int32 Id);
	void RefreshInspector(bool bSelectionChanged);
	void FillPmoi();
	void FillHistory();
	void FillDetections(int32 Table);
	void FillDetectionDetail(int32 Table);
	TSharedRef<SWidget> MakeDetectionTab(int32 Table);

	FText GetStatusText() const;
	FText GetSelectionText() const;
	FText GetTabLabel(int32 Tab) const;

	TSharedPtr<FFusionDataset> Data;
	TWeakObjectPtr<UMediaPlayer> Player;

	// CurrentFrame = the frame actually on screen (inspector, overlay and picking use it).
	// RequestedFrame = where the user wants to go; seeks are issued one at a time and coalesced,
	// and CurrentFrame only advances when the decoder reports the seek as done (+2 ticks for the texture).
	int32 CurrentFrame = 0;
	int32 RequestedFrame = 0;
	int32 InFlightFrame = 0;
	bool bSeekInFlight = false;
	int32 SettleTicks = 0;
	double SeekIssuedTime = 0.0;
	TOptional<FVector2D> PendingClick;
	FFusionSampleQueuePtr SampleQueue;
	int32 DisplayedFrame = -1;     // frame the media texture is showing (-1 = unknown)
	TArray<int32> PendingSamples;  // decoded frames not yet due (sample time > player clock), in arrival order
	int32 SeekRetries = 0;
	bool bUserMovedDuringSeek = false;
	int32 SelectedId = -1;
	int32 ActiveTab = 0;
	int32 WindowCycles = 4;        // RDI/CDI rows shown: cycles [k-W+1, k]
	bool bScrubbing = false;
	bool bWantPlay = false;        // user intent (button label, overlay, picking); the decoder is forced to follow it
	double PlayStartTime = 0.0;
	bool bOpened = false;
	TWeakObjectPtr<UMediaSource> MediaSource;
	int32 EndFrame = 0;            // last frame of the recording: playback pauses here
	bool bPlayAfterSeek = false;   // replay: play as soon as the first frame is shown
	bool bDecoderEnded = false;    // the decoder ran to the end of the file and stopped
	int32 LastRefreshedFrame = -1;

	TSharedPtr<SIsoTable> PmoiTable, HistoryTable;
	TSharedPtr<SObjectList> ObjectList;   // only if the data set asks for it (FFusionDataset::bUiObjectList)
	TSharedPtr<SHorizontalBox> TabBar, LegendBox;
	TSharedPtr<SWidgetSwitcher> Switcher;

	/** UI state of one detection table: picker options = row indices that reference the selected object. */
	struct FTableView
	{
		TSharedPtr<SIsoTable> Detail;
		TArray<TSharedPtr<int32>> Options;
		TSharedPtr<int32> Choice;
		TSharedPtr<SComboBox<TSharedPtr<int32>>> Combo;
	};
	TArray<FTableView> Views;          // index = FFusionDataset::Tables index

	TSharedPtr<FCalibDataset> Calib;
	TSharedPtr<SCalibrationView> CalibView;
	int32 CalibTab = INDEX_NONE;       // switcher index of the calibration tab

	/** Left pane: 0 = video, 1 = 3D view, 2 = video + 3D view. */
	int32 LeftMode = 0;
	TWeakObjectPtr<AFusion3DScene> Scene3D;
	void OnObjectPicked3D(int32 Id);
	TArray<int32> GetChosenRows() const;
};

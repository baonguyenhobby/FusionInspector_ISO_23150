#include "SFusionInspector.h"
#include "FusionDataset.h"
#include "SFusionVideoView.h"
#include "SIsoTable.h"
#include "SObjectList.h"
#include "SCalibrationView.h"
#include "CalibDataset.h"
#include "SFusion3DView.h"
#include "Fusion3DScene.h"
#include "MediaPlayer.h"
#include "MediaSource.h"
#include "FusionInspector.h"
#include "MediaTexture.h"
#include "IMediaTextureSample.h"
#include "Framework/Application/SlateApplication.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/SNullWidget.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SSplitter.h"
#include "Widgets/Layout/SWidgetSwitcher.h"
#include "Widgets/Input/SButton.h"
#include "Widgets/Input/SCheckBox.h"
#include "Widgets/Input/SSlider.h"
#include "Widgets/Input/SSpinBox.h"
#include "Widgets/Text/STextBlock.h"
#include "Styling/CoreStyle.h"
#include "HAL/PlatformTime.h"

#define LOCTEXT_NAMESPACE "FusionInspector"

namespace
{
	const FLinearColor TextDim(0.6f, 0.6f, 0.6f);
	const FLinearColor TextCurrent(1.f, 0.85f, 0.2f);
	FSlateFontInfo Font(int32 Size, const char* Face = "Regular") { return FCoreStyle::GetDefaultFontStyle(Face, Size); }

	FString ColorName(const FLinearColor& C)
	{
		if (C.R < 0.2f && C.G > 0.7f && C.B > 0.7f) return C.B > 0.9f ? TEXT("cyan") : TEXT("teal");
		if (C.R > 0.8f && C.G > 0.8f && C.B < 0.3f) return TEXT("yellow");
		if (C.R > 0.8f && C.G < 0.5f && C.B > 0.8f) return TEXT("magenta");
		return TEXT("colour");
	}

	TSharedRef<SWidget> MakeTabButton(TFunction<void()> OnClick, TAttribute<FText> Label, TAttribute<ECheckBoxState> State)
	{
		return SNew(SCheckBox)
			.Style(&FCoreStyle::Get().GetWidgetStyle<FCheckBoxStyle>("ToggleButtonCheckbox"))
			.IsFocusable(false)
			.IsChecked(State)
			.OnCheckStateChanged_Lambda([OnClick](ECheckBoxState) { OnClick(); })
			[
				SNew(SBox).Padding(FMargin(10.f, 4.f))
				[
					SNew(STextBlock).Text(Label).Font(Font(10, "Bold"))
				]
			];
	}
}

void SFusionInspector::Construct(const FArguments& InArgs)
{
	Data = InArgs._Dataset;
	Player = InArgs._MediaPlayer;
	MediaSource = InArgs._MediaSource;
	SampleQueue = InArgs._SampleQueue;
	Calib = InArgs._Calibration;
	Scene3D = InArgs._Scene3D;

	SAssignNew(PmoiTable, SIsoTable);
	SAssignNew(HistoryTable, SIsoTable);

	PmoiTable->SetColumns({ TEXT("ISO signal ID"), TEXT("Signal (ISO 23150 Annex A)"), TEXT("Value") },
		{ TEXT("Annex A signal ID"), TEXT("Signal name and unit"), TEXT("Value in the selected cycle") }, { 90.f, 300.f, 170.f });
	HistoryTable->SetColumns(
		{ TEXT("Cycle"), TEXT("t [s]"), TEXT("x [m]"), TEXT("y [m]"), TEXT("vx [m/s]"), TEXT("vy [m/s]"), TEXT("Exist [%]"), TEXT("Meas. status"), TEXT("Movement"), TEXT("Class"), TEXT("Sensors") },
		{ TEXT("A.1.6.1 Cycle counter"), TEXT("Cycle end time"), TEXT("A.2.15[0]"), TEXT("A.2.15[1]"), TEXT("A.2.24[0]"), TEXT("A.2.24[1]"), TEXT("A.2.1"), TEXT("A.2.9"), TEXT("A.2.32"), TEXT("A.2.12"), TEXT("Contributing sensors") },
		{ 50.f, 55.f, 60.f, 60.f, 65.f, 65.f, 60.f, 130.f, 120.f, 150.f, 110.f });
	Views.SetNum(Data->Tables.Num());
	for (FTableView& V : Views)
	{
		SAssignNew(V.Detail, SIsoTable);
		V.Detail->SetColumns({ TEXT("ISO signal ID"), TEXT("Signal (ISO 23150 Annex A)"), TEXT("Value") },
			{ TEXT("Annex A signal ID"), TEXT("Signal name and unit"), TEXT("Value of the chosen detection") }, { 90.f, 300.f, 170.f });
	}

	EndFrame = FMath::Max(0, Data->Frames.Num() - 1);
	const float MaxFrame = (float)FMath::Max(1, Data->Frames.Num() - 1);

	// Left pane: rendered BEV video, 3D view, or both (video on top)
	TSharedRef<SWidget> LeftPane =
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().FillHeight(1.f)
		[
			SNew(SBox)
			.Visibility_Lambda([this]() { return LeftMode == 1 ? EVisibility::Collapsed : EVisibility::Visible; })
			[
				SNew(SFusionVideoView)
				.Dataset(Data)
				.MediaTexture(InArgs._MediaTexture)
				.Frame_Lambda([this]() { return CurrentFrame; })
				.SelectedId_Lambda([this]() { return SelectedId; })
				.ShowOverlay_Lambda([this]() { return !IsPlaying() && !IsSettling(); })
				.OnVideoClicked(this, &SFusionInspector::OnVideoClicked)
				.SelectedRows_Lambda([this]() { return GetChosenRows(); })
			]
		]
		+ SVerticalBox::Slot().FillHeight(1.f).Padding(0.f, 4.f, 0.f, 0.f)
		[
			SNew(SBox)
			.Visibility_Lambda([this]() { return LeftMode == 0 || !Scene3D.IsValid() ? EVisibility::Collapsed : EVisibility::Visible; })
			[
				SNew(SFusion3DView)
				.Scene(Scene3D)
				.Frame_Lambda([this]() { return CurrentFrame; })
				.SelectedId_Lambda([this]() { return SelectedId; })
				.OnObjectPicked(this, &SFusionInspector::OnObjectPicked3D)
			]
		];
	if (Data->bUiObjectList)
	{
		// Object list below the video; drag the bar between them to resize.
		const TSharedRef<SWidget> ViewPane = LeftPane;
		LeftPane = SNew(SSplitter)
			.Orientation(Orient_Vertical)
			+ SSplitter::Slot().Value(0.6f)
			[
				ViewPane
			]
			+ SSplitter::Slot().Value(0.4f)
			[
				SAssignNew(ObjectList, SObjectList)
				.Dataset(Data)
				.SelectedId_Lambda([this]() { return SelectedId; })
				.OnObjectClicked(this, &SFusionInspector::OnObjectPicked3D)
			];
	}

	ChildSlot
	[
		SNew(SBorder)
		.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
		.BorderBackgroundColor(FLinearColor(0.015f, 0.018f, 0.022f))
		.Padding(6.f)
		[
			SNew(SSplitter)
			.Orientation(Orient_Horizontal)
			+ SSplitter::Slot().Value(0.6f)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().FillHeight(1.f)
				[
					LeftPane
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(0.f, 6.f, 0.f, 2.f)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth().Padding(2.f)
					[
						MakeTabButton([this]() { LeftMode = 0; }, LOCTEXT("ModeVideo", "Video"),
							TAttribute<ECheckBoxState>::Create(TAttribute<ECheckBoxState>::FGetter::CreateLambda([this]() { return LeftMode == 0 ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })))
					]
					+ SHorizontalBox::Slot().AutoWidth().Padding(2.f)
					[
						SNew(SBox).Visibility_Lambda([this]() { return Scene3D.IsValid() ? EVisibility::Visible : EVisibility::Collapsed; })
						[
							MakeTabButton([this]() { LeftMode = 1; }, LOCTEXT("Mode3D", "3D"),
								TAttribute<ECheckBoxState>::Create(TAttribute<ECheckBoxState>::FGetter::CreateLambda([this]() { return LeftMode == 1 ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })))
						]
					]
					+ SHorizontalBox::Slot().AutoWidth().Padding(2.f, 2.f, 12.f, 2.f)
					[
						SNew(SBox).Visibility_Lambda([this]() { return Scene3D.IsValid() ? EVisibility::Visible : EVisibility::Collapsed; })
						[
							MakeTabButton([this]() { LeftMode = 2; }, LOCTEXT("ModeBoth", "Video + 3D"),
								TAttribute<ECheckBoxState>::Create(TAttribute<ECheckBoxState>::FGetter::CreateLambda([this]() { return LeftMode == 2 ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })))
						]
					]
					+ SHorizontalBox::Slot().AutoWidth().Padding(2.f)
					[
						SNew(SButton).IsFocusable(false).Text(LOCTEXT("Back", "|<  -1"))
						.ToolTipText(LOCTEXT("BackTip", "Previous 50 ms cycle (Left arrow)"))
						.OnClicked_Lambda([this]() { SeekToFrame(RequestedFrame - 1); return FReply::Handled(); })
					]
					+ SHorizontalBox::Slot().AutoWidth().Padding(2.f)
					[
						SNew(SBox).WidthOverride(80.f)
						[
							SNew(SButton).IsFocusable(false).HAlign(HAlign_Center)
							.Text_Lambda([this]() { return IsPlaying() ? LOCTEXT("Pause", "Pause") : LOCTEXT("Play", "Play"); })
							.ToolTipText(LOCTEXT("PlayTip", "Play / pause (Space)"))
							.OnClicked_Lambda([this]() { TogglePlay(); return FReply::Handled(); })
						]
					]
					+ SHorizontalBox::Slot().AutoWidth().Padding(2.f)
					[
						SNew(SButton).IsFocusable(false).Text(LOCTEXT("Fwd", "+1  >|"))
						.ToolTipText(LOCTEXT("FwdTip", "Next 50 ms cycle (Right arrow)"))
						.OnClicked_Lambda([this]() { SeekToFrame(RequestedFrame + 1); return FReply::Handled(); })
					]
					+ SHorizontalBox::Slot().FillWidth(1.f).VAlign(VAlign_Center).Padding(8.f, 0.f)
					[
						SNew(SSlider)
						.IsFocusable(false)
						.Value_Lambda([this, MaxFrame]() { return FMath::Max(RequestedFrame, 0) / MaxFrame; })
						.OnMouseCaptureBegin_Lambda([this]() { bScrubbing = true; Pause(); })
						.OnMouseCaptureEnd_Lambda([this]() { bScrubbing = false; })
						.OnValueChanged_Lambda([this, MaxFrame](float V) { SeekToFrame(FMath::RoundToInt(V * MaxFrame)); })
					]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
					[
						SNew(SBox).WidthOverride(230.f)
						[
							SNew(STextBlock).Font(Font(10, "Bold")).Text_Lambda([this]() { return GetStatusText(); })
						]
					]
				]
				+ SVerticalBox::Slot().AutoHeight()
				[
					SNew(STextBlock).Font(Font(9)).ColorAndOpacity(TextDim)
					.Text(LOCTEXT("Help", "Space: play/pause   Left/Right: step one 50 ms cycle (Shift: 10)   Home/End   Click an object (pauses the video) to inspect it   Esc: clear selection   V: video / 3D / both"))
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(0.f, 2.f, 0.f, 0.f)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[ SNew(STextBlock).Font(Font(9, "Bold")).ColorAndOpacity(TextDim).Text(LOCTEXT("OvlLegend", "Inspector overlay:  ")) ]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[ SNew(STextBlock).Font(Font(9, "Bold")).ColorAndOpacity(FLinearColor(1.f, 1.f, 0.f)).Text(LOCTEXT("OvlSel", "yellow = selected object     ")) ]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[ SAssignNew(LegendBox, SHorizontalBox) ]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[ SNew(STextBlock).Font(Font(9, "Bold")).ColorAndOpacity(FLinearColor::White).Text(LOCTEXT("OvlChosen", "white = detection chosen in its tab     ")) ]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[ SNew(STextBlock).Font(Font(9)).ColorAndOpacity(TextDim).Text(LOCTEXT("OvlVideo", "(colours inside the video: see its legend)")) ]
				]
			]
			+ SSplitter::Slot().Value(0.4f)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().AutoHeight().Padding(4.f)
				[
					SNew(STextBlock).Font(Font(13, "Bold")).Text_Lambda([this]() { return GetSelectionText(); })
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(4.f, 0.f, 4.f, 4.f)
				[
					SNew(STextBlock).Font(Font(9)).ColorAndOpacity(TextDim).AutoWrapText(true)
					.Text(FText::FromString(FString::Printf(TEXT("%s  |  %s\n%s. One video frame = one 50 ms fusion cycle."), *Data->DatasetName, *Data->Scene, *Data->Fusion)))
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(2.f)
				[
					SNew(SHorizontalBox)
					+ SHorizontalBox::Slot().AutoWidth()
					[ SAssignNew(TabBar, SHorizontalBox) ]
					+ SHorizontalBox::Slot().FillWidth(1.f)
					[ SNullWidget::NullWidget ]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
					[
						SNew(STextBlock).Font(Font(9)).Text(LOCTEXT("Window", "Detection window [cycles]"))
						.ToolTipText(LOCTEXT("WindowTip", "Rows that reference the selected object, from cycles k-W+1 ... k (each table may use a larger minimum, e.g. 10 cycles for 2 Hz BEVFusion)"))
					]
					+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center)
					[
						SNew(SBox).WidthOverride(60.f)
						[
							SNew(SSpinBox<int32>).MinValue(1).MaxValue(400).Delta(1)
							.Value_Lambda([this]() { return WindowCycles; })
							.OnValueChanged_Lambda([this](int32 V) { WindowCycles = V; RefreshInspector(false); })
						]
					]
				]
				+ SVerticalBox::Slot().FillHeight(1.f).Padding(2.f)
				[
					SAssignNew(Switcher, SWidgetSwitcher)
					.WidgetIndex_Lambda([this]() { return ActiveTab; })
					+ SWidgetSwitcher::Slot()[ PmoiTable.ToSharedRef() ]
					+ SWidgetSwitcher::Slot()[ HistoryTable.ToSharedRef() ]
				]
			]
		]
	];

	// Data-driven part: one tab, picker and legend entry per detection table
	// Tab buttons in the order given by the data file (switcher index: 0 PMOI, 1 history, 2+t table t,
	// then the calibration tab, key "calib", if calibration data was loaded)
	CalibTab = Calib.IsValid() ? 2 + Data->Tables.Num() : INDEX_NONE;
	const int32 NumTabs = 2 + Data->Tables.Num() + (Calib.IsValid() ? 1 : 0);
	TArray<int32> Order;
	for (const FString& Key : Data->TabOrder)
	{
		int32 Index = Key == TEXT("pmoi") ? 0 : Key == TEXT("history") ? 1 : Key == TEXT("calib") ? CalibTab : INDEX_NONE;
		for (int32 t = 0; Index == INDEX_NONE && t < Data->Tables.Num(); ++t)
		{
			if (Data->Tables[t].Key == Key) { Index = 2 + t; }
		}
		if (Index != INDEX_NONE) { Order.AddUnique(Index); }
	}
	for (int32 Tab = 0; Tab < NumTabs; ++Tab) { Order.AddUnique(Tab); }
	for (const int32 Tab : Order)
	{
		TabBar->AddSlot().AutoWidth().Padding(2.f)
		[
			MakeTabButton([this, Tab]() { ActiveTab = Tab; },
				TAttribute<FText>::Create(TAttribute<FText>::FGetter::CreateLambda([this, Tab]() { return GetTabLabel(Tab); })),
				TAttribute<ECheckBoxState>::Create(TAttribute<ECheckBoxState>::FGetter::CreateLambda([this, Tab]() { return ActiveTab == Tab ? ECheckBoxState::Checked : ECheckBoxState::Unchecked; })))
		];
	}
	for (int32 t = 0; t < Data->Tables.Num(); ++t)
	{
		Switcher->AddSlot()[ MakeDetectionTab(t) ];
		const FDetectionTable& T = Data->Tables[t];
		LegendBox->AddSlot().AutoWidth().VAlign(VAlign_Center)
		[
			SNew(STextBlock).Font(Font(9, "Bold")).ColorAndOpacity(T.Color)
			.Text(FText::FromString(FString::Printf(TEXT("%s = its %s     "), *ColorName(T.Color), *T.Title)))
		];
	}
	if (Calib.IsValid())
	{
		Switcher->AddSlot()
		[
			SAssignNew(CalibView, SCalibrationView)
			.Calibration(Calib)
			.Cycle_Lambda([this]() { return Data->Frames.IsValidIndex(CurrentFrame) ? Data->Frames[CurrentFrame].Cycle : 0; })
			.Time_Lambda([this]() { return Data->Frames.IsValidIndex(CurrentFrame) ? Data->Frames[CurrentFrame].Time : 0.0; })
		];
	}
	RefreshInspector(true);
}

TArray<int32> SFusionInspector::GetChosenRows() const
{
	TArray<int32> Rows;
	for (const FTableView& V : Views) { Rows.Add(V.Choice.IsValid() ? *V.Choice : -1); }
	return Rows;
}

// ---------------------------------------------------------------- playback

bool SFusionInspector::IsPlaying() const
{
	return bWantPlay;   // user intent, not the decoder state (WMF may start playback on its own after a seek)
}

int32 SFusionInspector::FrameFromPlayerTime() const
{
	const double Seconds = Player.IsValid() ? Player->GetTime().GetTotalSeconds() : 0.0;
	return Data->ClampFrame(FMath::FloorToInt(Seconds * Data->Fps + 1e-3));
}

namespace
{
	// IMediaTextureSample::GetTime() returns FTimespan in older engines and FMediaTimeStamp in newer ones.
	FTimespan SampleTimeOf(const FTimespan& T) { return T; }
	template <typename TStamp> FTimespan SampleTimeOf(const TStamp& Stamp) { return Stamp.Time; }
}

void SFusionInspector::DrainSamples()
{
	if (!SampleQueue.IsValid()) return;
	TSharedPtr<IMediaTextureSample, ESPMode::ThreadSafe> Sample;
	while (SampleQueue->Dequeue(Sample))
	{
		if (Sample.IsValid())
		{
			const double Seconds = SampleTimeOf(Sample->GetTime()).GetTotalSeconds();
			PendingSamples.Add(Data->ClampFrame(FMath::RoundToInt(Seconds * Data->Fps)));   // sample time = frame start
		}
	}
	// Mirror UMediaTexture's choice: it shows the newest sample whose time is not later than the player clock;
	// samples ahead of the clock stay queued until the clock reaches them.
	const int32 ClockFrame = FrameFromPlayerTime();
	int32 Consumed = 0;
	while (Consumed < PendingSamples.Num() && PendingSamples[Consumed] <= ClockFrame)
	{
		DisplayedFrame = PendingSamples[Consumed];
		++Consumed;
	}
	if (Consumed > 0) { PendingSamples.RemoveAt(0, Consumed); }
	if (PendingSamples.Num() > 256) { PendingSamples.RemoveAt(0, PendingSamples.Num() - 256); }
}

void SFusionInspector::Pause()
{
	if (bWantPlay)
	{
		const int32 F = DisplayedFrame >= 0 ? DisplayedFrame : FrameFromPlayerTime();
		bWantPlay = false;
		Player->Pause();
		CurrentFrame = F;
		SeekToFrame(F);                 // snap: make the decoder hold exactly this frame
	}
}

void SFusionInspector::TogglePlay()
{
	if (!Player.IsValid()) return;
	if (IsPlaying())
	{
		Pause();
		return;
	}
	if (IsSettling())
	{
		return;                         // let the pending seek land first
	}
	if (CurrentFrame >= EndFrame)
	{
		SeekToFrame(0);                 // replay: FinishSeek() starts playing when the first frame is shown
		bPlayAfterSeek = true;
		return;
	}
	StartPlay();
}

void SFusionInspector::StartPlay()
{
	PendingClick.Reset();
	bSeekInFlight = false;
	SettleTicks = 0;
	bWantPlay = true;
	PlayStartTime = FPlatformTime::Seconds();
	Player->Play();
}

void SFusionInspector::SeekToFrame(int32 NewFrame)
{
	if (!Player.IsValid()) return;
	if (bWantPlay) { bWantPlay = false; Player->Pause(); }
	bPlayAfterSeek = false;
	RequestedFrame = Data->ClampFrame(NewFrame);
	if (!bSeekInFlight && SettleTicks == 0)
	{
		IssueSeek(RequestedFrame);
	}
	else
	{
		bUserMovedDuringSeek = true;    // coalesced: issued when the current seek lands
	}
}

void SFusionInspector::IssueSeek(int32 Frame, bool bRetry)
{
	InFlightFrame = Frame;
	bSeekInFlight = true;
	SeekIssuedTime = FPlatformTime::Seconds();
	if (!bRetry)
	{
		SeekRetries = 0;
		bUserMovedDuringSeek = false;
	}
	PendingSamples.Reset();             // the player flushes its sinks on seek
	if (bDecoderEnded && MediaSource.IsValid())
	{
		// WMF stops and rewinds at the end of the file, and seeks are not reliable after that: open the file again.
		// Tick() issues the seek as soon as the player is ready.
		bDecoderEnded = false;
		DisplayedFrame = -1;
		if (Player->OpenSource(MediaSource.Get())) { bOpened = false; return; }
		UE_LOG(LogFusionInspector, Warning, TEXT("Cannot open the video again"));
	}
	// Middle of the frame: the clock then selects exactly this frame's sample.
	Player->Seek(FTimespan::FromSeconds((Frame + 0.5) / Data->Fps));
}

void SFusionInspector::NotifySeekCompleted()
{
	// Not used for timing any more: the decoded sample time stamps (DrainSamples) are authoritative,
	// because the "seek completed" event can fire before the right picture reaches the texture.
}

void SFusionInspector::FinishSeek()
{
	CurrentFrame = InFlightFrame;       // = the frame the decoder actually delivered
	RefreshInspector(false);
	if (bUserMovedDuringSeek && RequestedFrame != CurrentFrame)
	{
		IssueSeek(RequestedFrame);      // user stepped again meanwhile
		return;
	}
	RequestedFrame = CurrentFrame;
	if (PendingClick.IsSet())
	{
		const FVector2D Px = PendingClick.GetValue();
		PendingClick.Reset();
		SelectObject(Data->PickObject(CurrentFrame, Px));
	}
	if (bPlayAfterSeek)
	{
		bPlayAfterSeek = false;
		if (CurrentFrame < EndFrame) { StartPlay(); }
	}
}

void SFusionInspector::Tick(const FGeometry& AllottedGeometry, const double InCurrentTime, const float InDeltaTime)
{
	SCompoundWidget::Tick(AllottedGeometry, InCurrentTime, InDeltaTime);
	if (!Player.IsValid()) return;

	DrainSamples();

	if (!bOpened && Player->IsReady())
	{
		bOpened = true;
		IssueSeek(RequestedFrame, SeekRetries > 0);      // first frame while paused, or the target after the file was opened again
	}

	// The decoder must follow the user's intent: WMF starts playing when the first seek is issued on a
	// freshly opened (stopped) source, so pause any playback that was not requested.
	if (!bWantPlay && Player->IsPlaying())
	{
		Player->Pause();
	}
	// End of the video reached (no looping): back to paused.
	if (bWantPlay && !Player->IsPlaying() && FPlatformTime::Seconds() - PlayStartTime > 0.5)
	{
		bWantPlay = false;
		RequestedFrame = CurrentFrame;
		if (!Player->IsPaused())
		{
			bDecoderEnded = true;
			if (CurrentFrame >= EndFrame - 20) { EndFrame = CurrentFrame; }   // the video may be a little shorter than the data
			SeekToFrame(CurrentFrame);  // keep the last picture instead of the rewound one
		}
	}

	if (bWantPlay && !bScrubbing)
	{
		CurrentFrame = RequestedFrame = (DisplayedFrame >= 0 ? DisplayedFrame : FrameFromPlayerTime());
		if (CurrentFrame >= EndFrame - 1)
		{
			SeekToFrame(EndFrame);      // pause on the last frame before the decoder reaches the end of the file and stops
		}
	}
	else if (bSeekInFlight && bOpened)
	{
		const double Age = FPlatformTime::Seconds() - SeekIssuedTime;
		if (DisplayedFrame == InFlightFrame && Age > 0.03)
		{
			bSeekInFlight = false;      // the right picture has been decoded
			SettleTicks = 1;            // ... and is on the texture next frame
		}
		else if (Age > 0.6)
		{
			if (!bUserMovedDuringSeek && SeekRetries < 1)
			{
				// The target picture has not shown up: ask once more.
				++SeekRetries;
				if (CurrentFrame >= EndFrame) { bDecoderEnded = true; }       // stuck at the end: open the file again
				IssueSeek(InFlightFrame, true);
			}
			else
			{
				// Accept what is really shown (or the target if no sample time stamps are available).
				if (DisplayedFrame >= 0) { InFlightFrame = DisplayedFrame; }
				bSeekInFlight = false;
				SettleTicks = 1;
			}
		}
	}

	if (!bSeekInFlight && SettleTicks > 0 && --SettleTicks == 0)
	{
		FinishSeek();
	}
	if (CurrentFrame != LastRefreshedFrame)
	{
		RefreshInspector(false);
	}
}

FReply SFusionInspector::OnKeyDown(const FGeometry& MyGeometry, const FKeyEvent& InKeyEvent)
{
	const FKey Key = InKeyEvent.GetKey();
	if (Key == EKeys::SpaceBar) { TogglePlay(); return FReply::Handled(); }
	if (Key == EKeys::Left)     { SeekToFrame(RequestedFrame - (InKeyEvent.IsShiftDown() ? 10 : 1)); return FReply::Handled(); }
	if (Key == EKeys::Right)    { SeekToFrame(RequestedFrame + (InKeyEvent.IsShiftDown() ? 10 : 1)); return FReply::Handled(); }
	if (Key == EKeys::Home)     { SeekToFrame(0); return FReply::Handled(); }
	if (Key == EKeys::End)      { SeekToFrame(Data->Frames.Num() - 1); return FReply::Handled(); }
	if (Key == EKeys::Escape)   { SelectObject(-1); return FReply::Handled(); }
	if (Key == EKeys::V && Scene3D.IsValid()) { LeftMode = (LeftMode + 1) % 3; return FReply::Handled(); }
	return FReply::Unhandled();
}

// ---------------------------------------------------------------- selection

void SFusionInspector::OnVideoClicked(FVector2D VideoPx)
{
	if (IsPlaying())
	{
		Pause();                        // a click while playing pauses on the current cycle
	}
	if (IsSettling())
	{
		PendingClick = VideoPx;         // pick once the frame on screen matches the data
	}
	else
	{
		SelectObject(Data->PickObject(CurrentFrame, VideoPx));
	}
	FSlateApplication::Get().SetKeyboardFocus(SharedThis(this), EFocusCause::SetDirectly);
}

void SFusionInspector::OnObjectPicked3D(int32 Id)
{
	if (IsPlaying())
	{
		Pause();                        // as in the video: a click pauses on the current cycle
	}
	SelectObject(Id);
	FSlateApplication::Get().SetKeyboardFocus(SharedThis(this), EFocusCause::SetDirectly);
}

void SFusionInspector::SelectObject(int32 Id)
{
	if (Id < 0 && SelectedId < 0) return;
	SelectedId = Id;
	RefreshInspector(true);
}

void SFusionInspector::RefreshInspector(bool bSelectionChanged)
{
	LastRefreshedFrame = CurrentFrame;
	if (ObjectList.IsValid()) { ObjectList->SetFrame(CurrentFrame); }
	FillPmoi();
	for (int32 t = 0; t < Views.Num(); ++t) { FillDetections(t); }
	if (bSelectionChanged)
	{
		FillHistory();
	}
	else if (SelectedId >= 0)
	{
		FillHistory();                  // cheap: re-colours the current cycle row
	}
}

void SFusionInspector::FillPmoi()
{
	TArray<FIsoRowPtr> Rows;
	const FFusionObject* O = SelectedId >= 0 ? Data->FindObject(CurrentFrame, SelectedId) : nullptr;
	if (SelectedId >= 0 && !O)
	{
		TSharedPtr<FIsoRow> R = MakeShared<FIsoRow>();
		R->Cells = { TEXT("-"), FString::Printf(TEXT("Object %d is not reported in cycle %d"), SelectedId, Data->Frames[CurrentFrame].Cycle), TEXT("(tentative, gated or deleted)") };
		R->Color = TextDim;
		Rows.Add(R);
	}
	if (O)
	{
		for (int32 i = 0; i < Data->PmoiColumns.Num(); ++i)
		{
			const FIsoColumn& C = Data->PmoiColumns[i];
			TSharedPtr<FIsoRow> R = MakeShared<FIsoRow>();
			const FString V = O->Values.IsValidIndex(i) ? O->Values[i] : FString();
			R->Cells = { C.Id, C.Name, C.Unit.IsEmpty() ? V : FString::Printf(TEXT("%s %s"), *V, *C.Unit) };
			if (C.Id.StartsWith(TEXT("debug"))) { R->Color = TextDim; }
			Rows.Add(R);
		}
	}
	PmoiTable->SetRows(MoveTemp(Rows));
}

void SFusionInspector::FillHistory()
{
	TArray<FIsoRowPtr> Rows;
	if (SelectedId >= 0)
	{
		for (int32 f = 0; f < Data->Frames.Num(); ++f)
		{
			const FFusionObject* O = Data->FindObject(f, SelectedId);
			if (!O) continue;
			const TArray<FString>& V = O->Values;
			auto Get = [&V](int32 Index) { return V.IsValidIndex(Index) ? V[Index] : FString(); };
			TSharedPtr<FIsoRow> R = MakeShared<FIsoRow>();
			R->Cells = { FString::FromInt(Data->Frames[f].Cycle), FString::Printf(TEXT("%.2f"), Data->Frames[f].Time),
				Get(FFusionDataset::PmoiCol_X), Get(FFusionDataset::PmoiCol_Y), Get(FFusionDataset::PmoiCol_Vx), Get(FFusionDataset::PmoiCol_Vy),
				Get(FFusionDataset::PmoiCol_Exist), Get(FFusionDataset::PmoiCol_Status), Get(FFusionDataset::PmoiCol_Movement),
				Get(FFusionDataset::PmoiCol_Class), Get(FFusionDataset::PmoiCol_Sensors) };
			if (f == CurrentFrame) { R->Color = TextCurrent; }
			Rows.Add(R);
		}
	}
	HistoryTable->SetRows(MoveTemp(Rows));
}

TSharedRef<SWidget> SFusionInspector::MakeDetectionTab(int32 Table)
{
	FTableView& V = Views[Table];
	const FDetectionTable& T = Data->Tables[Table];
	SAssignNew(V.Combo, SComboBox<TSharedPtr<int32>>)
		.IsFocusable(false)
		.OptionsSource(&V.Options)
		.OnGenerateWidget_Lambda([this, Table](TSharedPtr<int32> Item)
		{
			return SNew(STextBlock).Font(Font(10))
				.Text(FText::FromString(Item.IsValid() ? Data->RowLabel(Table, *Item, Data->Frames[CurrentFrame].Cycle) : FString()));
		})
		.OnSelectionChanged_Lambda([this, Table](TSharedPtr<int32> Item, ESelectInfo::Type)
		{
			Views[Table].Choice = Item;
			FillDetectionDetail(Table);
		})
		[
			SNew(STextBlock).Font(Font(10))
			.Text_Lambda([this, Table]()
			{
				const TSharedPtr<int32>& C = Views[Table].Choice;
				if (C.IsValid()) return FText::FromString(Data->RowLabel(Table, *C, Data->Frames[CurrentFrame].Cycle));
				return SelectedId < 0 ? LOCTEXT("NoObj", "Select an object first")
				                      : LOCTEXT("NoDet", "No row references this object in the window");
			})
		];

	return SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(2.f, 0.f, 2.f, 4.f)
		[
			SNew(STextBlock).Font(Font(9)).ColorAndOpacity(TextDim).Text(FText::FromString(T.Interface))
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(2.f, 2.f, 2.f, 6.f)
		[
			SNew(SHorizontalBox)
			+ SHorizontalBox::Slot().AutoWidth().VAlign(VAlign_Center).Padding(2.f, 0.f, 8.f, 0.f)
			[
				SNew(STextBlock).Font(Font(10, "Bold")).ColorAndOpacity(T.Color)
				.Text(FText::FromString(T.Picker))
				.ToolTipText(FText::FromString(FString::Printf(TEXT("Rows whose '%s' is the selected object, newest first"),
					T.Columns.IsValidIndex(T.RefCol) ? *T.Columns[T.RefCol].Name : TEXT("object reference"))))
			]
			+ SHorizontalBox::Slot().FillWidth(1.f)
			[
				V.Combo.ToSharedRef()
			]
		]
		+ SVerticalBox::Slot().FillHeight(1.f)
		[
			V.Detail.ToSharedRef()
		];
}

void SFusionInspector::FillDetections(int32 Table)
{
	const FDetectionTable& T = Data->Tables[Table];
	FTableView& V = Views[Table];
	const int32 PrevRow = V.Choice.IsValid() ? *V.Choice : -1;

	V.Options.Reset();
	const int32 Cycle = Data->Frames[CurrentFrame].Cycle;
	const int32 Window = FMath::Max(WindowCycles, T.MinWindow);   // slow inputs (2 Hz BEVFusion) always show their latest message
	if (const TArray<int32>* Idx = SelectedId >= 0 ? T.RowsByObject.Find(SelectedId) : nullptr)
	{
		for (int32 k = Idx->Num() - 1; k >= 0; --k)          // newest first
		{
			const int32 RowIndex = (*Idx)[k];
			const int32 C = T.Cycle[RowIndex];
			if (C > Cycle || C <= Cycle - Window) continue;
			V.Options.Add(MakeShared<int32>(RowIndex));
		}
	}

	// keep the user's choice if it is still in the window, otherwise take the newest
	V.Choice.Reset();
	for (const TSharedPtr<int32>& O : V.Options)
	{
		if (*O == PrevRow) { V.Choice = O; break; }
	}
	if (!V.Choice.IsValid() && V.Options.Num() > 0) { V.Choice = V.Options[0]; }

	if (V.Combo.IsValid())
	{
		V.Combo->RefreshOptions();
		if (V.Choice.IsValid()) { V.Combo->SetSelectedItem(V.Choice); }
		else { V.Combo->ClearSelection(); }
	}
	FillDetectionDetail(Table);
}

void SFusionInspector::FillDetectionDetail(int32 Table)
{
	const FDetectionTable& T = Data->Tables[Table];
	const TSharedPtr<int32>& Choice = Views[Table].Choice;
	TArray<FIsoRowPtr> Rows;
	if (Choice.IsValid() && T.Rows.IsValidIndex(*Choice))
	{
		const TArray<FString>& Cells = T.Rows[*Choice];
		for (int32 i = 0; i < T.Columns.Num(); ++i)
		{
			const FIsoColumn& C = T.Columns[i];
			const FString V = Cells.IsValidIndex(i) ? Cells[i] : FString();
			TSharedPtr<FIsoRow> R = MakeShared<FIsoRow>();
			R->Cells = { C.Id, C.Name, (C.Unit.IsEmpty() || V == TEXT("-")) ? V : FString::Printf(TEXT("%s %s"), *V, *C.Unit) };
			if (i == T.RefCol) { R->Color = TextCurrent; }                              // the link to the fused object
			else if (!C.Id.StartsWith(TEXT("A."))) { R->Color = TextDim; }              // derived / debug columns
			Rows.Add(R);
		}
	}
	Views[Table].Detail->SetRows(MoveTemp(Rows));
}

// ---------------------------------------------------------------- labels

FText SFusionInspector::GetStatusText() const
{
	if (!Player.IsValid() || !Player->IsReady())
	{
		return LOCTEXT("Opening", "Opening video...");
	}
	const FFusionFrame& F = Data->Frames[CurrentFrame];
	return FText::FromString(FString::Printf(TEXT("Cycle %d / %d    t = %.2f s%s"), F.Cycle, Data->Frames.Last().Cycle, F.Time,
		IsSettling() ? TEXT("   (seeking...)") : TEXT("")));
	// note: CurrentFrame is the decoded frame, so this label always matches the burned-in cycle number
}

FText SFusionInspector::GetSelectionText() const
{
	if (SelectedId < 0)
	{
		return LOCTEXT("NoSel", "No object selected - pause and click a box in the BEV");
	}
	const FFusionObject* O = Data->FindObject(CurrentFrame, SelectedId);
	if (!O)
	{
		return FText::FromString(FString::Printf(TEXT("Object ID %d  (not reported in this cycle)"), SelectedId));
	}
	return FText::FromString(FString::Printf(TEXT("Object ID %d   %s   %s"), SelectedId,
		*O->Values[FFusionDataset::PmoiCol_Class], *O->Values[FFusionDataset::PmoiCol_Movement]));
}

FText SFusionInspector::GetTabLabel(int32 Tab) const
{
	if (Tab == 0) return LOCTEXT("TabPmoi", "PMOI (fused)");
	if (Tab == 1) return LOCTEXT("TabHist", "Track history");
	if (Tab == CalibTab && CalibView.IsValid()) return CalibView->GetTabLabel();
	const int32 t = Tab - 2;
	if (!Data->Tables.IsValidIndex(t)) return FText::GetEmpty();
	return FText::FromString(FString::Printf(TEXT("%s (%d)"), *Data->Tables[t].Title, Views.IsValidIndex(t) ? Views[t].Options.Num() : 0));
}

#undef LOCTEXT_NAMESPACE

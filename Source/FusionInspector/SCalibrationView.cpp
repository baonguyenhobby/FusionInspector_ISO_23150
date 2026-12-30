#include "SCalibrationView.h"
#include "CalibDataset.h"
#include "SIsoTable.h"
#include "FusionInspector.h"
#include "Engine/Texture2D.h"
#include "IImageWrapper.h"
#include "IImageWrapperModule.h"
#include "Modules/ModuleManager.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Widgets/SBoxPanel.h"
#include "Widgets/Images/SImage.h"
#include "Widgets/Layout/SBorder.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/Layout/SSplitter.h"
#include "Widgets/Text/STextBlock.h"
#include "Styling/CoreStyle.h"

#define LOCTEXT_NAMESPACE "FusionInspectorCalib"

namespace
{
	const FLinearColor CalTextDim(0.6f, 0.6f, 0.6f);
	const FLinearColor CalSelected(1.f, 0.85f, 0.2f);
	const FLinearColor CalApplied(0.35f, 0.9f, 0.35f);
	const FLinearColor CalKept(1.f, 0.7f, 0.25f);
	const FVector2D ThumbSize(160.f, 90.f);
	constexpr int32 MaxCachedAtlases = 12;

	FSlateFontInfo CalFont(int32 Size, const char* Face = "Regular") { return FCoreStyle::GetDefaultFontStyle(Face, Size); }

	/** JPEG / PNG file -> transient BGRA texture (no mips, not streamed). */
	UTexture2D* LoadImageTexture(const FString& Path)
	{
		TArray<uint8> File;
		if (!FFileHelper::LoadFileToArray(File, *Path))
		{
			UE_LOG(LogFusionInspector, Warning, TEXT("Calibration image not found: %s"), *Path);
			return nullptr;
		}
		IImageWrapperModule& Module = FModuleManager::LoadModuleChecked<IImageWrapperModule>(FName("ImageWrapper"));
		const EImageFormat Format = Module.DetectImageFormat(File.GetData(), File.Num());
		if (Format == EImageFormat::Invalid) return nullptr;
		TSharedPtr<IImageWrapper> Wrapper = Module.CreateImageWrapper(Format);
		TArray64<uint8> Raw;
		if (!Wrapper.IsValid() || !Wrapper->SetCompressed(File.GetData(), File.Num()) || !Wrapper->GetRaw(ERGBFormat::BGRA, 8, Raw))
		{
			UE_LOG(LogFusionInspector, Warning, TEXT("Cannot decode %s"), *Path);
			return nullptr;
		}
		const int32 W = Wrapper->GetWidth(), H = Wrapper->GetHeight();
		UTexture2D* Texture = UTexture2D::CreateTransient(W, H, PF_B8G8R8A8);
		if (!Texture || !Texture->PlatformData || Texture->PlatformData->Mips.Num() == 0) return nullptr;
		Texture->SRGB = true;
		Texture->Filter = TF_Bilinear;
		FTexture2DMipMap& Mip = Texture->PlatformData->Mips[0];
		void* Dest = Mip.BulkData.Lock(LOCK_READ_WRITE);
		FMemory::Memcpy(Dest, Raw.GetData(), FMath::Min<int64>(Raw.Num(), (int64)W * H * 4));
		Mip.BulkData.Unlock();
		Texture->UpdateResource();
		return Texture;
	}
}

void SCalibrationView::Construct(const FArguments& InArgs)
{
	Calib = InArgs._Calibration;
	Cycle = InArgs._Cycle;
	Time = InArgs._Time;
	check(Calib.IsValid());

	ThumbBrushes.SetNum(Calib->Stages.Num());
	for (int32 s = 0; s < ThumbBrushes.Num(); ++s)
	{
		ThumbBrushes[s].ImageSize = ThumbSize;
		ThumbBrushes[s].DrawAs = ESlateBrushDrawType::NoDrawType;
		ThumbBrushes[s].SetUVRegion(Calib->Stages[s].UV);
	}
	ZoomBrush.DrawAs = ESlateBrushDrawType::NoDrawType;
	const int32 Default = Calib->FindStage(Calib->DefaultStage);
	SelectedStage = Default != INDEX_NONE ? Default : Calib->Stages.Num() - 1;
	ZoomBrush.ImageSize = Calib->Stages[SelectedStage].SizePx;
	ZoomBrush.SetUVRegion(Calib->Stages[SelectedStage].UV);

	SAssignNew(Table, SIsoTable);
	Table->SetColumns({ TEXT("Stage"), TEXT("Quantity"), TEXT("Value") },
		{ TEXT("Fig. 3.2 stage: L = LiDAR branch, C = camera branch, O = adaptive optimization, E = calibrated extrinsics"),
		  TEXT("What the stage produced in this calibration update"), TEXT("Value") },
		{ 50.f, 280.f, 260.f });

	ChildSlot
	[
		SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(2.f, 0.f, 2.f, 2.f)
		[
			SNew(STextBlock).Font(CalFont(9)).ColorAndOpacity(CalTextDim).AutoWrapText(true)
			.Text(FText::FromString(Calib->Title + TEXT(".  ") + Calib->Method))
		]
		+ SVerticalBox::Slot().AutoHeight().Padding(2.f, 2.f, 2.f, 4.f)
		[
			SNew(STextBlock).Font(CalFont(10, "Bold")).AutoWrapText(true)
			.ColorAndOpacity(this, &SCalibrationView::GetStatusColor)
			.Text(this, &SCalibrationView::GetStatusText)
		]
		+ SVerticalBox::Slot().FillHeight(1.f)
		[
			SNew(SSplitter).Orientation(Orient_Vertical)
			+ SSplitter::Slot().Value(0.62f)
			[
				SNew(SVerticalBox)
				+ SVerticalBox::Slot().AutoHeight()
				[
					MakeDiagram()
				]
				+ SVerticalBox::Slot().AutoHeight().Padding(2.f, 6.f, 2.f, 2.f)
				[
					SNew(STextBlock).Font(CalFont(9, "Bold")).AutoWrapText(true)
					.Text(this, &SCalibrationView::GetZoomCaption)
				]
				+ SVerticalBox::Slot().FillHeight(1.f).Padding(2.f)
				[
					SNew(SBorder)
					.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
					.BorderBackgroundColor(FLinearColor(0.06f, 0.06f, 0.07f))
					.Padding(2.f)
					[
						SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
						[
							SNew(SImage).Image(&ZoomBrush)
						]
					]
				]
			]
			+ SSplitter::Slot().Value(0.38f)
			[
				Table.ToSharedRef()
			]
		]
	];
}

// ---------------------------------------------------------------- diagram

TSharedRef<SWidget> SCalibrationView::MakeThumb(int32 Stage)
{
	const FCalibStage& S = Calib->Stages[Stage];
	return SNew(SBorder)
		.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
		.BorderBackgroundColor_Lambda([this, Stage]() { return FSlateColor(Stage == SelectedStage ? CalSelected : FLinearColor(0.14f, 0.14f, 0.15f)); })
		.Padding(2.f)
		.ToolTipText(FText::FromString(FString::Printf(TEXT("%s  %s  (Fig. 3.2: %s)\n%s\nClick to enlarge."), *S.Key, *S.Title, *S.Block, *S.Tip)))
		.OnMouseButtonDown_Lambda([this, Stage](const FGeometry&, const FPointerEvent&) { SelectStage(Stage); return FReply::Handled(); })
		[
			SNew(SVerticalBox)
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SBorder)
				.BorderImage(FCoreStyle::Get().GetBrush("WhiteBrush"))
				.BorderBackgroundColor(FLinearColor(0.02f, 0.02f, 0.02f))
				.Padding(FMargin(3.f, 1.f))
				[
					SNew(STextBlock).Font(CalFont(8, "Bold")).Text(FText::FromString(S.Key + TEXT("  ") + S.Title))
				]
			]
			+ SVerticalBox::Slot().AutoHeight()
			[
				SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
				[
					SNew(SImage).Image(&ThumbBrushes[Stage])
				]
			]
		];
}

TSharedRef<SWidget> SCalibrationView::MakeGroupRow(int32 Group)
{
	const FCalibGroup& G = Calib->Diagram[Group];
	TSharedRef<SHorizontalBox> Row = SNew(SHorizontalBox);
	for (int32 i = 0; i < G.Stages.Num(); ++i)
	{
		if (i > 0)
		{
			Row->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(2.f, 0.f)
			[
				SNew(STextBlock).Font(CalFont(12, "Bold")).ColorAndOpacity(CalTextDim).Text(FText::FromString(TEXT("\u2192")))
			];
		}
		Row->AddSlot().FillWidth(1.f).VAlign(VAlign_Top)
		[
			MakeThumb(G.Stages[i])
		];
	}
	return SNew(SVerticalBox)
		+ SVerticalBox::Slot().AutoHeight().Padding(0.f, 2.f)
		[
			SNew(STextBlock).Font(CalFont(9, "Bold")).ColorAndOpacity(CalTextDim).Text(FText::FromString(G.Title))
		]
		+ SVerticalBox::Slot().AutoHeight()
		[
			Row
		];
}

TSharedRef<SWidget> SCalibrationView::MakeDiagram()
{
	// Fig. 3.2: the two sensor branches (first two groups) run in parallel and both feed the
	// optimisation; the remaining groups (optimisation -> output) follow on one row.
	TSharedRef<SVerticalBox> Box = SNew(SVerticalBox);
	const int32 NumBranches = FMath::Min(2, Calib->Diagram.Num());
	for (int32 g = 0; g < NumBranches; ++g)
	{
		Box->AddSlot().AutoHeight().Padding(2.f, 1.f)[ MakeGroupRow(g) ];
	}
	if (Calib->Diagram.Num() > NumBranches)
	{
		Box->AddSlot().AutoHeight().HAlign(HAlign_Center).Padding(0.f, 2.f)
		[
			SNew(STextBlock).Font(CalFont(9, "Bold")).ColorAndOpacity(CalTextDim)
			.Text(LOCTEXT("Converge", "\u2193   line points (LiDAR) and line score maps (camera) feed the optimization   \u2193"))
		];
		TSharedRef<SHorizontalBox> Last = SNew(SHorizontalBox);
		for (int32 g = NumBranches; g < Calib->Diagram.Num(); ++g)
		{
			if (g > NumBranches)
			{
				Last->AddSlot().AutoWidth().VAlign(VAlign_Center).Padding(4.f, 0.f)
				[
					SNew(STextBlock).Font(CalFont(14, "Bold")).ColorAndOpacity(CalTextDim).Text(FText::FromString(TEXT("\u21D2")))
				];
			}
			Last->AddSlot().FillWidth((float)Calib->Diagram[g].Stages.Num())[ MakeGroupRow(g) ];
		}
		Box->AddSlot().AutoHeight().Padding(2.f, 1.f)[ Last ];
	}
	return Box;
}

// ---------------------------------------------------------------- state

void SCalibrationView::Tick(const FGeometry& AllottedGeometry, const double InCurrentTime, const float InDeltaTime)
{
	SCompoundWidget::Tick(AllottedGeometry, InCurrentTime, InDeltaTime);
	const int32 U = Calib->UpdateForCycle(Cycle.Get());
	if (U != ShownUpdate)
	{
		ShowUpdate(U);
	}
	else if (Time.Get() != LastTableTime)
	{
		FillTable();                    // same update, new cycle: only the age row changes
	}
}

UTexture2D* SCalibrationView::GetAtlas(int32 Update)
{
	for (int32 i = 0; i < AtlasCache.Num(); ++i)
	{
		if (AtlasCache[i].Update == Update)
		{
			FAtlasEntry Entry = AtlasCache[i];
			AtlasCache.RemoveAt(i);
			AtlasCache.Add(Entry);      // most recently used last
			return Entry.Texture.IsValid() ? Entry.Texture->Get() : nullptr;
		}
	}
	UTexture2D* Texture = LoadImageTexture(Calib->ImagePath(Update));
	FAtlasEntry Entry;
	Entry.Update = Update;
	Entry.Texture = MakeShared<TStrongObjectPtr<UTexture2D>>(Texture);   // keeps it alive (not a UPROPERTY)
	AtlasCache.Add(Entry);
	if (AtlasCache.Num() > MaxCachedAtlases)
	{
		AtlasCache.RemoveAt(0);         // the brushes never point to the oldest entry: it is not on screen
	}
	return Texture;
}

void SCalibrationView::ShowUpdate(int32 Update)
{
	ShownUpdate = Update;
	UTexture2D* Texture = Update != INDEX_NONE ? GetAtlas(Update) : nullptr;
	const ESlateBrushDrawType::Type DrawAs = Texture ? ESlateBrushDrawType::Image : ESlateBrushDrawType::NoDrawType;
	for (FSlateBrush& B : ThumbBrushes)
	{
		B.SetResourceObject(Texture);
		B.DrawAs = DrawAs;
	}
	ZoomBrush.SetResourceObject(Texture);
	ZoomBrush.DrawAs = DrawAs;
	FillTable();
}

void SCalibrationView::SelectStage(int32 Stage)
{
	if (!Calib->Stages.IsValidIndex(Stage)) return;
	SelectedStage = Stage;
	ZoomBrush.ImageSize = Calib->Stages[Stage].SizePx;
	ZoomBrush.SetUVRegion(Calib->Stages[Stage].UV);
}

void SCalibrationView::FillTable()
{
	LastTableTime = Time.Get();
	TArray<FIsoRowPtr> Rows;
	if (Calib->Updates.IsValidIndex(ShownUpdate))
	{
		const FCalibUpdate& U = Calib->Updates[ShownUpdate];
		TSharedPtr<FIsoRow> Age = MakeShared<FIsoRow>();
		Age->Cells = { TEXT("Cycle"), TEXT("Age of this result at the selected cycle"),
			FString::Printf(TEXT("%.0f ms  (update %d of %d)"), FMath::Max(0.0, LastTableTime - U.Time) * 1000.0, ShownUpdate + 1, Calib->Updates.Num()) };
		Age->Color = CalSelected;
		Rows.Add(Age);
		for (const TArray<FString>& Cells : U.Rows)
		{
			TSharedPtr<FIsoRow> R = MakeShared<FIsoRow>();
			R->Cells = Cells;
			while (R->Cells.Num() < 3) { R->Cells.Add(FString()); }
			const FString& Stage = R->Cells[0];
			if (R->Cells[1].StartsWith(TEXT("Decision"))) { R->Color = U.bAccepted ? CalApplied : CalKept; }
			else if (Stage == TEXT("Input") || Stage.StartsWith(TEXT("C")) || Stage.StartsWith(TEXT("L"))) { R->Color = FLinearColor(0.8f, 0.8f, 0.8f); }
			Rows.Add(R);
		}
	}
	Table->SetRows(MoveTemp(Rows));
}

// ---------------------------------------------------------------- labels

FText SCalibrationView::GetStatusText() const
{
	if (!Calib->Updates.IsValidIndex(ShownUpdate))
	{
		// First result after this cycle (the calibration may restart at a scene cut).
		const double Now = Time.Get();
		for (const FCalibUpdate& Next : Calib->Updates)
		{
			if (Next.Time > Now)
			{
				return FText::FromString(FString::Printf(
					TEXT("Cycle %d: no calibration result yet - the sliding window is still filling (first result at t = %.2f s)."),
					Cycle.Get(), Next.Time));
			}
		}
		return FText::FromString(FString::Printf(TEXT("Cycle %d: no calibration result."), Cycle.Get()));
	}
	const FCalibUpdate& U = Calib->Updates[ShownUpdate];
	return FText::FromString(FString::Printf(TEXT("Cycle %d shows update %d (result at t = %.2f s, %.0f ms old):  %s"),
		Cycle.Get(), ShownUpdate + 1, U.Time, FMath::Max(0.0, Time.Get() - U.Time) * 1000.0,
		U.bAccepted ? TEXT("candidate APPLIED, extrinsics updated") : TEXT("candidate rejected, extrinsics kept")));
}

FSlateColor SCalibrationView::GetStatusColor() const
{
	if (!Calib->Updates.IsValidIndex(ShownUpdate)) return FSlateColor(CalTextDim);
	return FSlateColor(Calib->Updates[ShownUpdate].bAccepted ? CalApplied : CalKept);
}

FText SCalibrationView::GetZoomCaption() const
{
	const FCalibStage& S = Calib->Stages[SelectedStage];
	return FText::FromString(FString::Printf(TEXT("%s  %s  -  %s"), *S.Key, *S.Title, *S.Tip));
}

FText SCalibrationView::GetTabLabel() const
{
	const int32 U = Calib->UpdateForCycle(Cycle.Get());
	return U == INDEX_NONE ? LOCTEXT("TabCalibNone", "Extrinsic calibration (-)")
		: FText::FromString(FString::Printf(TEXT("Extrinsic calibration (upd %d)"), U + 1));
}

#undef LOCTEXT_NAMESPACE

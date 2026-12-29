#pragma once
#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "Styling/SlateBrush.h"
#include "UObject/StrongObjectPtr.h"

class FCalibDataset;
class SIsoTable;
class UTexture2D;

/**
 * "Extrinsic calibration" tab: what the online LiDAR-camera calibration (book Section 3.2) does in
 * the selected 50 ms cycle, laid out like Fig. 3.2:
 *   LiDAR branch   L1 Point cloud -> L2 Local mapping -> L3 Feature extraction -> L4 Filtration
 *   Camera branch  C1 Image -> C2 Preprocessing -> C3 Line extraction -> C4 Filtration
 *   both feed      O1/O2 Adaptive optimization -> E1/E2 Calibrated extrinsics
 * Thumbnails are cells of one atlas JPEG per calibration update; click one to enlarge it.
 * Below: the numbers of that update (point / segment counts, scores, decision, estimate, T_cam<-ego).
 * A cycle shows the newest update whose result is available at the end of the cycle.
 */
class SCalibrationView : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SCalibrationView) {}
	SLATE_ARGUMENT(TSharedPtr<const FCalibDataset>, Calibration)
	/** Fusion cycle and time (s) on screen. */
	SLATE_ATTRIBUTE(int32, Cycle)
	SLATE_ATTRIBUTE(double, Time)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	virtual void Tick(const FGeometry& AllottedGeometry, const double InCurrentTime, const float InDeltaTime) override;

	/** Short tab label, e.g. "Extrinsic calibration (upd 12)". */
	FText GetTabLabel() const;

private:
	void ShowUpdate(int32 Update);
	void SelectStage(int32 Stage);
	void FillTable();
	UTexture2D* GetAtlas(int32 Update);
	TSharedRef<SWidget> MakeDiagram();
	TSharedRef<SWidget> MakeGroupRow(int32 Group);
	TSharedRef<SWidget> MakeThumb(int32 Stage);
	FText GetStatusText() const;
	FSlateColor GetStatusColor() const;
	FText GetZoomCaption() const;

	TSharedPtr<const FCalibDataset> Calib;
	TAttribute<int32> Cycle;
	TAttribute<double> Time;

	int32 ShownUpdate = -2;            // -2 = nothing shown yet, INDEX_NONE = no result in this cycle
	int32 SelectedStage = 0;
	double LastTableTime = -1.0;

	// Brushes are created once (stable addresses for SImage); only their texture / UV change.
	TArray<FSlateBrush> ThumbBrushes;  // index = stage
	FSlateBrush ZoomBrush;

	/** Decoded atlas textures, most recently used last. */
	struct FAtlasEntry
	{
		int32 Update = INDEX_NONE;
		TSharedPtr<TStrongObjectPtr<UTexture2D>> Texture;
	};
	TArray<FAtlasEntry> AtlasCache;

	TSharedPtr<SIsoTable> Table;
};

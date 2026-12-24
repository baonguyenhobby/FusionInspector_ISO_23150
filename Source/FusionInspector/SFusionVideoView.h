#pragma once
#include "CoreMinimal.h"
#include "Widgets/SLeafWidget.h"
#include "Styling/SlateBrush.h"

class FFusionDataset;
class UMediaTexture;

DECLARE_DELEGATE_OneParam(FOnVideoClicked, FVector2D /*VideoPixel*/);

/**
 * Draws the media texture (the rendered BEV video) letterboxed into the widget and overlays,
 * for the selected object: its box outline and every detection-table row (radar point, camera box,
 * BEVFusion box, ...) whose object reference (ISO 23150 A.4.3 or tracker association) points to it. Clicks are reported in video pixels.
 */
class SFusionVideoView : public SLeafWidget
{
public:
	SLATE_BEGIN_ARGS(SFusionVideoView) {}
	SLATE_ARGUMENT(TSharedPtr<const FFusionDataset>, Dataset)
	SLATE_ARGUMENT(UMediaTexture*, MediaTexture)
	SLATE_ATTRIBUTE(int32, Frame)
	SLATE_ATTRIBUTE(int32, SelectedId)
	SLATE_ATTRIBUTE(bool, ShowOverlay)
	/** Row chosen in the picker of each detection table (index = table), -1 = none. */
	SLATE_ATTRIBUTE(TArray<int32>, SelectedRows)
	SLATE_EVENT(FOnVideoClicked, OnVideoClicked)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);

	virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& AllottedGeometry, const FSlateRect& MyCullingRect,
		FSlateWindowElementList& OutDrawElements, int32 LayerId, const FWidgetStyle& InWidgetStyle, bool bParentEnabled) const override;
	virtual FVector2D ComputeDesiredSize(float) const override;
	virtual FReply OnMouseButtonDown(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;
	virtual FReply OnMouseMove(const FGeometry& MyGeometry, const FPointerEvent& MouseEvent) override;
	virtual void OnMouseLeave(const FPointerEvent& MouseEvent) override;
	virtual FCursorReply OnCursorQuery(const FGeometry& MyGeometry, const FPointerEvent& CursorEvent) const override;

private:
	/** Letterbox: video pixel -> widget local. */
	void ComputeFit(const FVector2D& LocalSize, FVector2D& OutOffset, float& OutScale) const;
	FVector2D LocalToVideo(const FGeometry& Geometry, const FVector2D& ScreenPos) const;

	TSharedPtr<const FFusionDataset> Dataset;
	FSlateBrush VideoBrush;
	TAttribute<int32> Frame;
	TAttribute<int32> SelectedId;
	TAttribute<bool> ShowOverlay;
	TAttribute<TArray<int32>> SelectedRows;
	FOnVideoClicked OnVideoClicked;
	int32 HoveredId = -1;
};

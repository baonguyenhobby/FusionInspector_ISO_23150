#pragma once
#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/Views/SListView.h"

class FFusionDataset;

DECLARE_DELEGATE_OneParam(FOnObjectRowClicked, int32 /*Object ID*/);

/** One fused object of the shown cycle. The cells are read by the row widgets every frame, so rows are updated in place. */
struct FObjectListItem
{
	int32 Id = -1;
	TArray<FString> Cells;
	FLinearColor Color = FLinearColor::White;
};
typedef TSharedPtr<FObjectListItem> FObjectListItemPtr;

/** Scrollable table of all fused objects (PMOI) of the shown cycle, nearest first. A click on a row reports its object ID. */
class SObjectList : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SObjectList) {}
	SLATE_ARGUMENT(TSharedPtr<FFusionDataset>, Dataset)
	SLATE_ATTRIBUTE(int32, SelectedId)
	SLATE_EVENT(FOnObjectRowClicked, OnObjectClicked)
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	/** Shows the objects of this video frame; keeps the scroll position. */
	void SetFrame(int32 Frame);

private:
	TSharedRef<ITableRow> OnGenerateRow(FObjectListItemPtr Item, const TSharedRef<STableViewBase>& OwnerTable);

	TSharedPtr<FFusionDataset> Data;
	TAttribute<int32> SelectedId;
	FOnObjectRowClicked OnObjectClicked;
	TSharedPtr<SListView<FObjectListItemPtr>> List;
	TArray<FObjectListItemPtr> Items;
	int32 Cycle = 0;
};

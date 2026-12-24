#pragma once
#include "CoreMinimal.h"
#include "Widgets/SCompoundWidget.h"
#include "Widgets/Views/SListView.h"
#include "Widgets/Views/SHeaderRow.h"

/** One row of text cells; Color tints the whole row (e.g. current cycle highlighted). */
struct FIsoRow
{
	TArray<FString> Cells;
	FLinearColor Color = FLinearColor(0.9f, 0.9f, 0.9f);
};
typedef TSharedPtr<FIsoRow> FIsoRowPtr;

/** Generic multi-column table with ISO 23150 headers ("A.4.17[0]" + name + unit). */
class SIsoTable : public SCompoundWidget
{
public:
	SLATE_BEGIN_ARGS(SIsoTable) {}
	SLATE_END_ARGS()

	void Construct(const FArguments& InArgs);
	void SetColumns(const TArray<FString>& HeaderLines, const TArray<FString>& Tooltips, const TArray<float>& Widths);
	void SetRows(TArray<FIsoRowPtr>&& InRows);
	int32 NumRows() const { return Rows.Num(); }

private:
	TSharedRef<ITableRow> OnGenerateRow(FIsoRowPtr Item, const TSharedRef<STableViewBase>& OwnerTable);

	TSharedPtr<SHeaderRow> Header;
	TSharedPtr<SListView<FIsoRowPtr>> List;
	TArray<FIsoRowPtr> Rows;
};
